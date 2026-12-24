# jetson_ws

ระบบยืนยันการหยิบบน Jetson (ROS 2 Humble, C++) ใช้ม่านแสง GL-R, GL-V และกล้อง Hikvision
ใช้เฝ้าดูและบันทึกผลเท่านั้น **ห้ามใช้เป็นระบบความปลอดภัย**

> โค้ดนี้ยังไม่เคย compile หรือรันจริง ครั้งแรกให้ทำตามลำดับด้านล่างบน Jetson

```text
gc_modbus_driver   (GL-R) ─┐
                           ├→ shelf_mapper ─→ /shelf/hands ───┐
glv_serial_driver  (GL-V) ─┘                                  ├→ fusion_node → trial_logger
deepstream_node    (กล้อง) ─→ /deepstream/detections ─────────┘
```

ทุก node แยก process กัน

## ติดตั้งครั้งแรก

```bash
scripts/install_deps.sh
scripts/build.sh          # build แล้วรันเทสต์
scripts/test_mock.sh      # ทดสอบทั้งระบบโดยไม่ต่ออุปกรณ์ ราว 1 นาที
```

ถ้ายังไม่มี DeepStream ใช้ `scripts/build.sh --no-deepstream` แล้วรันด้วย `camera:=false`

นำค่ากล้องจาก workspace เดิมมาใช้ (ไฟล์มีรหัสผ่าน และ Git ไม่เก็บไฟล์นี้):

```bash
install -m 600 /dev/null models/camera.local.yaml
sed -e 's/^hand_detect:/deepstream_node:/' -e '/roi_polygon:/d' ~/kosen/runtime/hand_detect/config/camera.local.yaml > models/camera.local.yaml
```

Model ใช้ไฟล์เดิมที่ `~/kosen/runtime/hand_detect/config/infer.local.txt`
ถ้าใช้ model อื่น ให้ตั้ง `INFER_CONFIG=/path/to/infer.txt`

## รัน

ปิดระบบเดิมใน `~/kosen` ก่อน เพราะ serial port และชื่อ topic ใช้ร่วมกันไม่ได้

```bash
scripts/check_devices.sh
scripts/run.sh                  # ระบบจริง
scripts/run.sh display:=true    # เปิดหน้าต่างกล้องด้วย
scripts/run.sh latency:=true    # วัดความหน่วงระหว่างม่านแสง
scripts/run.sh rosbridge:=true  # ให้ LightCurtainMonitor ต่อเข้ามาได้
```

`rosbridge` เปิดพอร์ต 9090 โดยไม่มีรหัสผ่าน ใช้เฉพาะในเครือข่ายที่ไว้ใจได้

## ทดลองหนึ่งครั้ง

```bash
source install/setup.bash
ros2 topic pub --once /fusion/request std_msgs/msg/String "{data: R2C3}"     # สั่งช่อง
# สอดมือหรือวัตถุ รอจนขึ้นผลบนจอ แล้วบอกว่าเกิดอะไรขึ้นจริง
ros2 topic pub --once /trial/label std_msgs/msg/String "{data: hand R2C3}"   # หรือ "{data: object}"
```

ผลอยู่ใน `data/trials/trials_*.csv` แถวละหนึ่งครั้ง มีผลของทั้ง 3 วิธี เวลา และเหตุผล
`fusion_node` ไม่ได้อ่าน label จึงไม่มีทางรู้เฉลย

- FCR = สัดส่วน `CONFIRMED` ในแถวที่ `should_confirm` เป็น 0
- FRR = สัดส่วน `WITHHELD` ในแถวที่ `should_confirm` เป็น 1

## ค่าที่ต้องวัดจากของจริง

| ค่า | ไฟล์ | วิธีวัด |
|---|---|---|
| `zones` | `pick_bringup/config/cell_zones.yaml` | คำนวณจากภาพจริงด้วย `tools/camera_zones.py` และตรวจด้วยมือเปล่าแล้ว 20/20 ช่อง ถ้าขยับกล้องต้องคำนวณและตรวจใหม่ |
| `initial_y_minus_x_delay_s` | `light_curtain/config/curtains.yaml` | รัน `latency:=true` สอดมือ 20 ครั้ง ใช้ค่ากลางของ entry (หารด้วย 1000) |
| `camera_delay_s` | `pick_fusion/config/fusion.yaml` | ถ่ายนาฬิกาจับเวลาผ่านกล้อง เทียบกับเวลาจริง |
| `x_edges`, `y_edges` | `light_curtain/config/curtains.yaml` | หมายเลข beam ที่ขอบแต่ละช่อง |

แก้ YAML แล้วเปิดระบบใหม่ได้เลย ไม่ต้อง build ซ้ำ

## ข้อจำกัด

- ม่านแสงนับจำนวนชิ้นไม่ได้ และไม่ครอบคลุมคอลัมน์ 5
- `pick_sets` ยังเป็นชุดสุ่มเดิม ไม่ใช่รายการ part จริง
- `fusion_node` ตัดสินทีละคำสั่งจาก `/fusion/request` ยังไม่ผูกกับรายการหยิบใน `/shelf/pick_list`

## บันทึกจาก Jetson จริง (2026-12-23)

- Build, gtest และ `test_mock.sh` ผ่านบน Orin NX (L4T R36.4.7, Humble, DeepStream 7.1, 15 W)
- Jetson ไม่มีอินเทอร์เน็ต ติดตั้ง libmodbus จากไฟล์แทน `install_deps.sh`: `sudo dpkg -i ~/jetson_ws/deps/debs/*.deb`
- `deepstream_node` รวมการแก้จาก `hand_detect` ใน `~/kosen` แล้ว (ROI polygon, disable-dpb, RGBA copy, display_max_fps)
- กล้อง + run6b (1280x720) แบบไม่แสดงหน้าจอ: 16 fps, pipeline age กลาง 0.25-0.27 s, สูงสุดที่เห็น 1.0 s จึงตั้ง `reach_grace_s: 1.5`
- GL-R (GC-1000 port B, register 1482, ผ่าน `eno1` 192.168.0.100) และ GL-V (ESP ผ่าน FTDI USB) อ่านได้จริง 52 และ 40 beam ถ้า GL-R ขึ้นว่าถูกบังครบทุก beam ให้เช็ก port และไฟเลี้ยงก่อน
- ตรวจโซนด้วยมือเปล่า 1 รอบ (ไม่มีม่านแสง): มืออยู่ในโซนถูกช่อง 20/20 แต่ R2C1, R3C1, R4C1, R4C2, R5C1 กล้องไม่เห็นมือขณะค้างอยู่ข้างใน เห็นแค่ตอนเข้าและออก (5-8 เฟรม)
- กล้องแยกคอลัมน์ได้ แต่แยกชั้นที่ติดกันไม่ได้ ชั้นต้องใช้ GL-R

## ทดสอบครบ 20 ช่องบนจอ Jetson

```bash
~/jetson_ws/scripts/trial.sh
```

เปิดทั้งระบบพร้อมหน้าต่างกล้อง และหน้าต่าง `Pick trial` ที่บอกช่องกับผล กด `q` ใน `Pick trial` เพื่อหยุดทั้งหมด ผลอยู่ใน `data/trials/`

## หยิบจริงตามรายการ

```bash
~/jetson_ws/scripts/pick.sh          # ม่านแสง + กล้อง + GUI (ปิดหน้าต่างเพื่อหยุด)
~/jetson_ws/scripts/pick.sh mock     # ลองโดยไม่ใช้อุปกรณ์
```

- เลือก Set แล้วกด **Start** หยิบช่องสีเขียว จะนับชิ้นเมื่อม่านแสงบอกช่องถูก **และ** กล้องเห็นมือในโซนของช่องนั้น
- กล้องต้องเห็นมือในโซนนั้นตั้งแต่เฟรมแรกถึงเฟรมสุดท้ายห่างกันอย่างน้อย 0.5 วินาที และมีเฟรมที่ confidence 80% ขึ้นไป ระหว่างนั้นมือถูกชั้นบังได้ วัตถุที่ถูกมองเป็นมือแค่แวบเดียวจึงไม่นับ (`min_visible_s` ใน `fusion.yaml`)
- มือต้องขยับพร้อมม่านแสง: ถ้ามือเดิมอยู่นิ่งในภาพตั้งแต่ก่อน beam ถูกบัง 0.4 วินาที จนหลัง beam ว่าง 0.4 วินาที จะไม่นับ เพราะกล้องมองจากด้านบน มือที่จ่อหน้าชั้นหนึ่งจึงซ้อนกับโซนของชั้นถัดลงไป (`still_lead_s`, `still_travel`)
- ถ้ากล้องไม่ยืนยัน จะไม่นับและขึ้น `VERIFY` ถ้าหยิบไปแล้วจริงให้กด **Accept this reach** (บันทึกเป็น `MANUAL`)
- ผลทุกครั้งอยู่ใน `data/trials/picks_*.csv`
- กดปุ่ม Mode ให้ขึ้น `SENSORS` เพื่อดูค่าสดของม่านแสง (ช่อง แถว คอลัมน์ beam) และกล้อง (มือ confidence ตำแหน่ง) แยกกัน โหมดนี้ไม่บันทึกอะไร
- กดปุ่ม Mode ให้ขึ้น `TIMING` แล้วกด **Start recording** / **Stop and save** เพื่อจับเวลาตั้งแต่กล้องเห็นมือข้างที่สอดเข้าไปครั้งแรก จนระบบยืนยันว่าหยิบถูกช่อง โดยไม่รอให้มือออก (เฉพาะครั้งที่หยิบถูกใน Set) ได้ไฟล์ `timing_*.csv` และ `timing_*_summary.csv` ใน `data/trials` สลับไปหน้า CELLS ระหว่างบันทึกได้
- Set 11 คือหยิบทุกช่อง ช่องละ 5 ครั้ง (100 ครั้ง) สำหรับทดสอบ
- ถ้าเพิ่ม Set ต้องเพิ่มจำนวนใน `gui/LightCurtainMonitor/MainWindow.cs` ด้วย
- Set 1-10 ยังเป็นรายการสุ่มเดิม แก้รายการจริงที่ `pick_sets` ใน `light_curtain/config/curtains.yaml`
- ใช้ `require_camera:=false` ถ้าต้องการให้ม่านแสงตัดสินอย่างเดียว
