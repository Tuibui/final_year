"""Vectorised pick-confirmation episodes for the 5 x 4 monitored cells. NON-SAFETY.

Each episode is one of the five integrated-test scenarios in the thesis. The rack,
beam and camera geometry is the measured model. Sensor delays, dropouts and detection
errors are ASSUMED ranges, not measurements. The hand detector is idealised: it sees
the true simulated position with noise, never a rendered image. There is no physics,
so the environment runs on tensors instead of stepping Isaac Sim.
"""

import json
from dataclasses import dataclass, replace

import torch
from rack import COLS, ROWS, SCENE
from tensordict import TensorDict

DT, STEPS, HISTORY = 0.05, 80, 16
SCENARIOS = ("correct", "wrong_bin", "non_hand", "no_crossing", "time_mismatch")
FEATURES = 12
FALSE_CONFIRM_COST, DELAY_COST = 5.0, 0.2  # design choices, relative to 1 for a correct decision


@dataclass(frozen=True)
class Sensors:
    """Per-episode uniform ranges. Every value is an assumption to replace with data."""

    curtain_delay: tuple = (0.03, 0.08)
    column_lag: tuple = (0.0, 0.12)  # GL-V after GL-R, around the recorded 57 ms
    curtain_loss: float = 0.05  # chance of one invalid burst per axis
    camera_delay: tuple = (0.10, 0.35)
    recall: tuple = (0.85, 0.99)
    false_rate: tuple = (0.0, 0.02)  # per frame
    pixel_noise: tuple = (0.005, 0.02)  # fraction of the image size
    distractor: float = 0.3  # a hand elsewhere while an object breaks the beams


NOMINAL = Sensors()
SHIFTED = replace(NOMINAL, camera_delay=(0.35, 0.55), recall=(0.6, 0.8), false_rate=(0.02, 0.05))

WIDE = replace(NOMINAL, camera_delay=(0.10, 0.55), recall=(0.6, 0.99), false_rate=(0.0, 0.05))


class Camera:
    """The fitted Hikvision projection, normalised to 0-1 image coordinates."""

    def __init__(self, device):
        from scipy.spatial.transform import Rotation

        profile = json.loads(SCENE.with_name("hikvision.json").read_text())
        rotation = Rotation.from_euler("xyz", profile["rotation_xyz_deg"], degrees=True).as_matrix()
        flip = torch.diag(torch.tensor([1.0, -1.0, -1.0]))
        self.matrix = (torch.tensor(rotation, dtype=torch.float32) @ flip).to(device)
        self.lens = torch.tensor(profile["lens_m"], device=device)
        self.half = torch.deg2rad(torch.tensor(profile["fov_deg"], dtype=torch.float32, device=device)) / 2
        self.k1 = profile["k1"]

    def __call__(self, points):
        ray = (points - self.lens) @ self.matrix.T
        uv = ray[..., :2] / ray[..., 2:]
        radius = uv.norm(dim=-1, keepdim=True).clamp_min(1e-9)
        angle = radius.atan()
        edge = self.half * (1 + self.k1 * self.half**2)
        return 0.5 * (1 + uv * angle * (1 + self.k1 * angle**2) / radius / edge)


class Episodes:
    """Pre-computed sensor streams, exactly as they would arrive at the fusion node."""

    def __init__(self, device, sensors=NOMINAL, seed=0):
        self.device, self.sensors = device, sensors
        self.rng = torch.Generator(device).manual_seed(seed)
        self.rows = torch.tensor(ROWS, device=device)
        self.cols = torch.tensor(COLS[:4], device=device)
        self.beam_z = 1.28 - 0.02 * torch.arange(52, device=device)  # display order, top first
        self.beam_x = -0.500925 + 0.02 * torch.arange(40, device=device)
        self.camera = Camera(device)

    def uniform(self, shape, low=0.0, high=1.0):
        return low + (high - low) * torch.rand(shape, device=self.device, generator=self.rng)

    def normal(self, shape):
        return torch.randn(shape, device=self.device, generator=self.rng)

    def cell_point(self, cell):
        n = len(cell)
        x = self.cols[cell % 4] + (0.03 * self.normal(n)).clamp(-0.07, 0.07)
        z = self.rows[cell // 4] + (0.02 * self.normal(n)).clamp(-0.05, 0.05)
        return x, z

    def make(self, count, weights=(0.4, 0.15, 0.15, 0.15, 0.15), scenario=None):
        n, s = count, self.sensors
        if scenario is None:
            scenario = torch.multinomial(torch.tensor(weights, device=self.device), n, True, generator=self.rng)
        target = torch.randint(20, (n,), device=self.device, generator=self.rng)
        shift = torch.randint(1, 20, (n,), device=self.device, generator=self.rng)
        other = (target + shift) % 20
        # Half of the wrong reaches go to a horizontal or vertical neighbour.
        side = target + torch.where(target % 4 < 3, 1, -1)
        level = target + torch.where(target // 4 < 4, 4, -4)
        near = torch.where(self.uniform(n) < 0.5, side, level)
        other = torch.where(self.uniform(n) < 0.5, near, other)
        entered = torch.where(scenario == 1, other, target)
        x, z = self.cell_point(entered)

        # Beam crossing interval, then the interval with a hand in view.
        start = self.uniform(n, 0.7, 1.6)
        stop = start + self.uniform(n, 0.3, 1.2)
        is_hand = scenario <= 1
        lead, trail = self.uniform(n, 0.2, 0.5), self.uniform(n, 0.2, 0.5)
        seen_from, seen_to = start - lead, stop + trail
        length, gap = self.uniform(n, 0.3, 0.8), self.uniform(n, 0.6, 1.2)
        before = (self.uniform(n) < 0.5) & (start - gap > 0.2)
        late = scenario == 4
        seen_from = torch.where(late, torch.where(before, start - gap - length, stop + gap), seen_from)
        seen_to = torch.where(late, torch.where(before, start - gap, stop + gap + length), seen_to)
        # Scenario 3: a hand hovers near the target. Scenario 2: sometimes a hand elsewhere.
        hand_x, hand_z = x, z
        ox, oz = self.cell_point(other)
        elsewhere = scenario == 2
        hand_x, hand_z = torch.where(elsewhere, ox, hand_x), torch.where(elsewhere, oz, hand_z)
        has_hand = ~elsewhere | (self.uniform(n) < s.distractor)
        crosses = scenario != 3

        # Curtain samples, one per control step and axis, each with its own data age.
        clock = DT * torch.arange(STEPS, device=self.device)[None]
        delay_x = self.uniform((n, 1), *s.curtain_delay) + self.uniform((n, STEPS), 0, DT)
        delay_y = delay_x + self.uniform((n, 1), *s.column_lag)
        half_x = torch.where(is_hand, 0.045, self.uniform(n, 0.012, 0.06))
        half_z = torch.where(is_hand, 0.024, self.uniform(n, 0.012, 0.05))
        hit_z = (self.beam_z[None] - z[:, None]).abs() <= half_z[:, None]
        hit_x = (self.beam_x[None] - x[:, None]).abs() <= half_x[:, None]

        def axis(hit, delay, cells):
            inside = crosses[:, None] & (clock - delay >= start[:, None]) & (clock - delay < stop[:, None])
            count_ = hit.sum(1)
            centre = (hit * torch.arange(hit.shape[1], device=self.device)).sum(1) / count_.clamp_min(1)
            index = ((centre + 0.5) * cells / hit.shape[1]).long().clamp(0, cells - 1)
            lost_at = self.uniform((n, 1), 0, DT * STEPS)
            lost = (self.uniform((n, 1)) < s.curtain_loss) & (clock >= lost_at)
            lost &= clock < lost_at + self.uniform((n, 1), 0.2, 0.6)
            blocked = inside & (count_ > 0)[:, None] & ~lost
            return ~lost, blocked * count_[:, None], blocked, index

        valid_r, count_r, on_r, row = axis(hit_z, delay_x, 5)
        valid_c, count_c, on_c, col = axis(hit_x, delay_y, 4)
        match = on_r & on_c & ((row * 4 + col) == target)[:, None]

        # Camera frames at 15 Hz. Each step sees the newest frame that has arrived.
        frames = int(STEPS * DT * 15) + 1
        shot = torch.arange(frames, device=self.device)[None] / 15
        noise = self.uniform((n, 1), *s.pixel_noise)
        depth = -0.114 + 0.176 * (((shot - start[:, None]) / 0.2 + 1).clamp(0, 1)
                                  * ((stop[:, None] - shot) / 0.2 + 1).clamp(0, 1))
        depth = torch.where(is_hand[:, None], depth, self.uniform((n, 1), -0.16, -0.09))
        point = torch.stack([hand_x[:, None].expand_as(depth), depth, hand_z[:, None].expand_as(depth)], -1)
        pixel = self.camera(point) + noise[..., None] * self.normal((n, frames, 2))
        visible = has_hand[:, None] & (shot >= seen_from[:, None]) & (shot < seen_to[:, None])
        found = visible & (self.uniform((n, frames)) < self.uniform((n, 1), *s.recall))
        ghost = ~found & (self.uniform((n, frames)) < self.uniform((n, 1), *s.false_rate))
        pixel = torch.where(ghost[..., None], self.uniform((n, frames, 2)), pixel)
        score = torch.where(ghost, self.uniform((n, frames), 0.3, 0.7),
                            (0.85 + 0.1 * self.normal((n, frames))).clamp(0.3, 1.0))
        index = torch.floor((clock - self.uniform((n, 1), *s.camera_delay)) * 15).long()
        fresh = (index >= 0) & (index != torch.nn.functional.pad(index, (1, 0), value=-1)[:, :-1])
        index = index.clamp(0, frames - 1)
        hand = fresh & (found | ghost).gather(1, index)
        score = score.gather(1, index) * hand
        centre = torch.stack([self.cols[target % 4], torch.full((n,), 0.038, device=self.device),
                              self.rows[target // 4]], -1)
        offset = pixel.gather(1, index[..., None].expand(-1, -1, 2)) - self.camera(centre)[:, None]
        offset = offset * hand[..., None]

        features = torch.stack([
            valid_r, valid_c, count_r / 5, count_c / 5,
            on_r * (row - target // 4)[:, None] / 2, on_c * (col - target % 4)[:, None] / 2,
            match, fresh, hand, score, 5 * offset[..., 0], 5 * offset[..., 1]], -1).float()
        return {"scenario": scenario, "target": target, "features": features, "match": match,
                "healthy": valid_r & valid_c, "hand": hand, "score": score,
                "distance": torch.where(hand, offset.norm(dim=-1), torch.inf),
                "start": start, "should_confirm": scenario == 0}


def last_time(event):
    """Time of the latest event at each step, or -inf."""
    clock = DT * torch.arange(event.shape[1], device=event.device).float()
    return torch.where(event, clock, -torch.inf).cummax(1).values


def allowed(data):
    """Hard limit on any policy: healthy curtains and the target cell seen within 0.6 s."""
    clock = DT * torch.arange(STEPS, device=data["match"].device)
    return data["healthy"] & (clock - last_time(data["match"]) <= 0.6 + 1e-6)


def rule(data, window, threshold=0.3, radius=torch.inf):
    """Thesis AND rule. Returns the confirmation step, or STEPS if withheld."""
    seen = data["hand"] & (data["score"] >= threshold) & (data["distance"] <= radius)
    curtain, camera = last_time(data["match"]), last_time(seen)
    both = torch.isfinite(curtain) & torch.isfinite(camera)
    ok = both & ((curtain - camera).nan_to_num(torch.inf).abs() <= window + 1e-6) & data["healthy"]
    return torch.where(ok.any(1), ok.float().argmax(1), STEPS)


def utility(good, confirmed, delay):
    """Outcome value shared by the policy reward and the rule tuning. Delay in seconds."""
    value = torch.where(good, 1 - DELAY_COST * delay, -FALSE_CONFIRM_COST)
    return torch.where(confirmed, value, torch.where(good, -1.0, 1.0))


class FusionEnv:
    """rsl_rl vector environment. One action: above 1 confirms, otherwise wait.

    An episode that ends without a confirmation is withheld, as in the thesis. The critic
    also sees the true scenario and entry time. The policy never does.
    """

    num_actions = 1
    max_episode_length = STEPS
    KEYS = ("features", "target", "scenario", "start", "should_confirm", "allowed")

    def __init__(self, num_envs, device="cuda:0", sensors=NOMINAL, seed=0, pool=32768):
        self.num_envs, self.device, self.pool_size = num_envs, device, max(pool, num_envs)
        self.cfg = {"sensors": repr(sensors)}
        self.source = Episodes(device, sensors, seed)
        self.used = self.pool_size
        self.data = self.draw(num_envs)
        self.episode_length_buf = torch.zeros(num_envs, dtype=torch.long, device=device)
        self.ids = torch.arange(num_envs, device=device)

    def draw(self, count):
        """Take unused episodes, generating a new pool when the current one runs out."""
        if self.used + count > self.pool_size:
            pool = self.source.make(self.pool_size)
            pool["allowed"] = allowed(pool)
            self.pool, self.used = {k: pool[k] for k in self.KEYS}, 0
        rows = slice(self.used, self.used + count)
        self.used += count
        return {k: v[rows].clone() for k, v in self.pool.items()}

    def get_observations(self):
        now = self.episode_length_buf
        policy = observe(self.data, now)
        kind = torch.nn.functional.one_hot(self.data["scenario"], len(SCENARIOS)).float()
        since = (now * DT - self.data["start"])[:, None]
        return TensorDict({"policy": policy, "critic": torch.cat([policy, kind, since], 1)}, [self.num_envs])

    def step(self, actions):
        now = self.episode_length_buf
        confirm = (actions[:, 0] > 1) & self.data["allowed"][self.ids, now]
        done = confirm | (now == STEPS - 1)
        value = utility(self.data["should_confirm"], confirm, now * DT - self.data["start"])
        reward = value * done
        self.episode_length_buf = torch.where(done, 0, now + 1)
        renew = done.nonzero()[:, 0]
        if len(renew):
            for key, tensor in self.draw(len(renew)).items():
                self.data[key][renew] = tensor
        return self.get_observations(), reward, done.long(), {"time_outs": torch.zeros_like(done)}


def observe(data, now):
    """The last HISTORY arrivals, plus the target and elapsed time. No labels."""
    n = len(now)
    steps = now[:, None] - torch.arange(HISTORY - 1, -1, -1, device=now.device)
    window = data["features"].gather(1, steps.clamp_min(0)[..., None].expand(-1, -1, FEATURES))
    window = window * (steps >= 0)[..., None]
    rest = torch.stack([data["target"] // 4 / 4, data["target"] % 4 / 3, now / STEPS], 1)
    return torch.cat([window.reshape(n, -1), rest], 1).float()
