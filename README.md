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
- `elevator_robot/experiment_results/`: các chặng hoàn thành trong hai ngày **04/12 và 08/12/2026**, theo từng phiên.
- `report_tools/`: mã xử lý số liệu, vẽ hình và kiểm thử phục vụ quyển đồ án; dữ liệu tổng hợp theo từng ngày.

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

Mỗi lượt là một chặng từ phòng xuất phát đến phòng đích. Bộ dữ liệu công bố chỉ giữ lượt có kết quả `COMPLETED`, bước cuối `COMPLETED` và tầng robot báo về khớp tầng đích.

| Ngày | Phiên có lượt hoàn thành | Cùng tầng | Liên tầng | Tổng lượt | Lệnh MQTT |
|---|---:|---:|---:|---:|---:|
| [04/12/2026](report_tools/data/experiments/2026-12-04) | 3 | 6 | 9 | 15 | 47 |
| [08/12/2026](report_tools/data/experiments/2026-12-08) | 4 | 6 | 13 | 19 | 65 |
| **Tổng** | **7** | **12** | **22** | **34** | **112** |

Trong [dữ liệu theo phiên](elevator_robot/experiment_results), `trials.csv` ghi kết quả từng chặng, `steps.csv` ghi thời gian từng bước và `commands.csv` ghi phản hồi MQTT. Dùng `trip_id` để đối chiếu với trace manager và `request_id` để ghép lệnh với phản hồi. Log sự kiện đã lọc theo lượt. Tuyến và số chu kỳ trong `metadata.json` là kế hoạch ban đầu. Các thống kê mô tả những chặng đã hoàn thành, vì vậy tập công bố không dùng để tính tỷ lệ thành công trên toàn bộ lần thử.

Mỗi thư mục tổng hợp theo ngày có bảng chặng, bước, lệnh, tệp thống kê và tệp đối chiếu. Để tạo lại từ thư mục gốc của repo, chạy:

```bash
python3 report_tools/scripts/summarize_experiments_20261204.py --date 2026-12-04
python3 report_tools/scripts/summarize_experiments_20261204.py --date 2026-12-08
```

Script đối chiếu thời gian với trace manager. Sai lệch AMCL chỉ được tính kiểm tra lại khi mã băm cấu hình phòng của phiên trùng với bản cấu hình trong repo. Sai lệch đo tay nằm ở cột `manual_end_error_cm`.

## Kiểm thử phần mềm

Kiểm thử C độc lập, từ thư mục firmware:

```bash
gcc -std=c11 -Wall -Wextra -Werror -Isrc/mqtt src/mqtt/elevator_sync.c test/test_elevator_sync.c -o /tmp/test_elevator_sync
/tmp/test_elevator_sync
```

Kiểm thử Python nằm trong `elevator_robot/src/elevator_robot/test`. Bài kiểm thử chéo Python/C cần đặt `ESP_PROJECT_DIR` tới thư mục firmware và tải phụ thuộc cJSON bằng quy trình build ESP-IDF/PlatformIO trước khi chạy. Các bài kiểm thử trên máy tính không thay thế thử nghiệm robot thực tế.

## Video demo

[Video minh họa sản phẩm](https://drive.google.com/drive/folders/1sYD19Z81hJ4OYa7zxeWvXKrJFlTFrnKO?hl=vi)
