# Pick monitor

เวอร์ชันสมบูรณ์ของ `main_workspace/tools/LightCurtainMonitor` (ตัวเดิมไม่ถูกแก้) เพิ่มสถานะกล้อง แถบบอกว่าต้องทำอะไร ประวัติการหยิบ และปุ่ม **Accept this reach**

เปิดบนจอ Jetson: `~/jetson_ws/scripts/pick.sh` ปิดหน้าต่างเพื่อหยุดทั้งระบบ

Jetson ไม่ต้องมี .NET ให้ build จากเครื่องที่มี .NET SDK แล้วคัดลอก `gui/app` ไป:

```bash
cd gui
dotnet test LightCurtainMonitor.Tests -c Release
dotnet publish LightCurtainMonitor -c Release -r linux-arm64 --self-contained true -o app
```
