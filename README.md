# Giao tiếp giữa robot với thang máy

Đồ án tốt nghiệp của **Nguyễn Tuấn Khải**, ngành Kỹ thuật máy tính, Trường Đại học Công nghệ – Đại học Quốc gia Hà Nội. Cán bộ hướng dẫn: **TS. Phạm Duy Hưng**.

**Đề tài:** Nghiên cứu, phát triển giao tiếp giữa robot với thang máy phục vụ di chuyển giữa các tầng nhà.

Hệ thống dùng TurtleBot 4, ROS 2 Jazzy, Nav2 và ESP32, trao đổi yêu cầu và trạng thái qua MQTT. ESP32 mô phỏng thang máy hai tầng. Robot đi tới điểm chờ, phối hợp vào/ra cabin, chuyển bản đồ, khởi tạo lại AMCL và tiếp tục đến phòng đích. Đề tài hướng tới bổ sung khả năng giao tiếp cho thang máy chưa có giao diện kết nối với robot; bản này chưa triển khai ghép nối với bộ điều khiển thang máy thật.

## Cấu trúc

- `elevator_robot/src/`: gói ROS 2, giao diện, bộ điều phối, giao thức MQTT, công cụ ghi nhận và các bài kiểm thử.
- `elevator_robot/config/`: cấu hình phòng, đường tham chiếu, Nav2 và định vị.
- `elevator_robot/docs/`: tài liệu giao thức và thực nghiệm.
- `Esp32_CH340_2/`: firmware ESP-IDF/PlatformIO, cấu hình phụ thuộc và kiểm thử máy trạng thái C.
- `Map_turtlebot/`: bản đồ `map4` (tầng 1) và `map5` (tầng 2), gồm PGM và YAML.
- `elevator_robot/experiment_results/`: chỉ ba phiên ngày **04/12/2026**.
- `report_tools/`: mã xử lý số liệu, vẽ hình và kiểm thử phục vụ quyển đồ án; dữ liệu tổng hợp chỉ của ngày 04/12.

Đây là bản chụp các tệp làm việc hiện tại, bao gồm các thay đổi chưa commit ở dự án gốc. Không phải bản phục dựng chính xác mã chạy tại thời điểm thực nghiệm. Không đưa lịch sử Git, môi trường Python, thư mục biên dịch và thư viện do trình quản lý phụ thuộc tải về vào repo.

## Chuẩn bị và chạy

Cần môi trường ROS 2 Jazzy, Nav2, hệ thống TurtleBot 4, MQTT broker (Eclipse Mosquitto), cùng các phụ thuộc Python theo `package.xml` và các lệnh import của chương trình. Giao diện sử dụng PySide6. Firmware dùng PlatformIO với ESP-IDF; các thư viện Espressif được khai báo trong `src/idf_component.yml` và `dependencies.lock`.

### Cấu hình theo máy triển khai

1. Trong `Esp32_CH340_2/src/network/wifi_manager.c`, thay `YOUR_WIFI_SSID` và `YOUR_WIFI_PASSWORD` bằng thông tin Wi-Fi cục bộ. Bản công bố đã bỏ thông tin Wi-Fi thật; không commit lại mật khẩu.
2. Kiểm tra địa chỉ MQTT trong chương trình robot và ESP32, bảo đảm hai phía truy cập được broker. Địa chỉ IP cục bộ trong cấu hình/bản ghi là thông tin của bố trí thử nghiệm, không phải địa chỉ dùng chung cho mọi máy.
3. Điều chỉnh các đường dẫn tuyệt đối `/home/khai/...` trong cấu hình và mã nguồn theo vị trí clone. Đặc biệt, `elevator_manager.py` dùng `CONFIG_FILE`, `WAYPOINTS_FILE` và bản đồ trong `Map_turtlebot`. Các công cụ thử riêng có thể dùng đường dẫn bản đồ khác.
4. Kiểm tra namespace `robot3`, các action/service Nav2, bản đồ, tư thế ban đầu và tầng hiện tại trước khi giao nhiệm vụ. Cấu hình YAML phải được nạp cho các node tương ứng; lệnh chạy manager không tự khởi động toàn bộ Nav2.

Sau khi cài đủ phụ thuộc, biên dịch gói ROS 2:

```bash
cd elevator_robot
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 run elevator_robot elevator_manager
```

Mở terminal khác, nạp cùng môi trường rồi chạy giao diện:

```bash
ros2 run elevator_robot elevator_gui
```

Biên dịch firmware từ thư mục `Esp32_CH340_2`:

```bash
pio run
```

Việc nạp firmware cần chọn đúng cổng ESP32 trên máy triển khai. Xem `platformio.ini` để kiểm tra bo mạch và tốc độ monitor.

## Dữ liệu thực nghiệm

| Phiên | Thư mục | Lượt ghi nhận | Lượt hoàn thành |
|---|---|---:|---:|
| A | `20261204_172940_bded4b6a` | 2 | 2 |
| B | `20261204_173650_5cab6c2c` | 8 | 8 |
| C | `20261204_175412_8b62c907` | 6 | 5 |

Giữ đầy đủ bản ghi của ba phiên: tổng cộng 16 lượt, trong đó 15 hoàn thành và một lượt lỗi đóng cửa. Tập phân tích trong quyển chọn 15 lượt hoàn thành, gồm 6 cùng tầng và 9 khác tầng. Dữ liệu gốc và tệp tổng hợp được lưu riêng để có thể kiểm tra quy tắc chọn mẫu. Không đưa các phiên ngày khác vào repo.

`metadata.json` ghi điều kiện thử và cấu hình; `trials.csv` ghi kết quả chuyến; `steps.csv` ghi các bước; `commands.csv` ghi lệnh MQTT; các tệp JSONL ghi sự kiện. Mã băm trong dữ liệu phản ánh các tệp nguồn tại thời điểm ghi/tổng hợp và không phải cam kết rằng bản mã hiện tại trùng với phiên thực nghiệm.

Các script trong `report_tools/scripts` được giữ theo bố trí của workspace gốc. Khi chạy trên máy khác, cần chỉnh đường dẫn đầu vào/đầu ra ở đầu script; tạo các thư mục đầu ra như `figures` khi cần. Script kiểm thử host là mã công cụ, không kèm kết quả kiểm thử các ngày trước.

## Kiểm thử phần mềm

Kiểm thử C độc lập, từ thư mục firmware:

```bash
gcc -std=c11 -Wall -Wextra -Werror -Isrc/mqtt src/mqtt/elevator_sync.c test/test_elevator_sync.c -o /tmp/test_elevator_sync
/tmp/test_elevator_sync
```

Kiểm thử Python nằm trong `elevator_robot/src/elevator_robot/test`. Bài kiểm thử chéo Python/C cần đặt `ESP_PROJECT_DIR` tới thư mục firmware và tải phụ thuộc cJSON bằng quy trình build ESP-IDF/PlatformIO trước khi chạy. Các bài kiểm thử trên máy tính không thay thế thử nghiệm robot thực tế.

## Video demo

[Video minh họa sản phẩm](https://drive.google.com/drive/folders/1sYD19Z81hJ4OYa7zxeWvXKrJFlTFrnKO?hl=vi)
