# Đo thực nghiệm giao tiếp robot–thang

Từ thư mục `elevator_robot`, sau khi nạp môi trường ROS và các package, đặt cùng đường dẫn
JSONL phía manager và runner. Với hai máy, dùng đường dẫn tới cùng một tệp trên ổ chia sẻ.
Mỗi lần chạy runner tạo một thư mục kết quả mới.

Terminal manager:

```bash
export ELEVATOR_EXPERIMENT_LOG=/tmp/elevator-manager-experiment.jsonl
ros2 run elevator_robot elevator_manager
```

Terminal runner:

```bash
python3 src/elevator_robot/elevator_robot/experiment_runner.py \
  --route 101 201 101 --cycles 3 --network campus \
  --condition 'Xuất phát phòng 101, khu vực thử không có vật cản' \
  --manager-log /tmp/elevator-manager-experiment.jsonl
```

- Chọn `--network campus` hoặc `--network private` theo mạng đang thử.
  `--broker-host` ghi broker dự kiến và đối chiếu với broker manager công bố.
- Thêm `--measure` để nhập khoảng cách ngang (cm) giữa một điểm chuẩn cố định trên robot
  và dấu đích trên sàn. Dùng cùng điểm chuẩn cho mọi lượt. Nhấn Enter để bỏ qua phép đo.
  Thời gian nhập số đo nằm ngoài thời gian hành trình.
- Khi đã thấy mã chuyến mới mà sau khoảng 2 s chưa thấy `STARTING` của mã đó trong tệp
  manager, runner báo lỗi, lưu lượt hiện tại và dừng phiên trước khi gửi lệnh kế tiếp.

## Dữ liệu và cách thống kê

- `trials.csv` chứa kết quả từng chặng, hai nguồn thời gian, độ lệch AMCL, số đo thủ công
  và các thời gian chuyển tiếp trong quá trình phối hợp. `manager_total_s` tính từ
  `STARTING` đến `trip_finished`. `elapsed_s` tính từ lúc runner gửi phòng đích đến khi
  nhận trạng thái cuối. Hai nguồn thời gian được tổng hợp riêng theo tuyến.
- `steps.csv` ưu tiên trace của manager. Khi thiếu mốc đầu hoặc cuối, runner dùng mốc
  nhận status cho cả lượt. `AWAITING_STATUS` là thời gian tới status đầu tiên của chuyến.
- `commands.csv` có một dòng cho mỗi yêu cầu MQTT quan sát được trong trace.
  `attempts` đếm lần Paho nhận gửi, `retries` đếm các lần nhận gửi sau lần đầu,
  `publish_calls` gồm cả lần gọi publish trả lỗi. Phản hồi được ghép theo request ID và
  các trường tương quan của giao thức. Độ trễ dùng lần gửi đầu tiên được Paho nhận và
  timestamp phản hồi trên đồng hồ monotonic của manager. Độ trễ tới `COMPLETED` gồm cả
  thời gian thang thực hiện thao tác. Khi yêu cầu trạng thái kết thúc nhờ snapshot mới,
  kết quả là `STATUS_OBSERVED`; có thể có hoặc không có phản hồi ghép cặp.
- `manager_events.jsonl` lưu cấu hình thực tế từng chuyến, các lần gửi và phản hồi,
  mốc xác nhận giữ cửa, định vị, gửi goal và hủy goal. Các phép đo MQTT và phối hợp
  cần bật trace manager.
- `ABORTED_LINK` dùng cho lỗi kết nối hoặc heartbeat đã được manager xác định.
  Mẫu số của tỷ lệ hoàn thành là số lượt đã ghi trừ `ABORTED_LINK`. Thống kê thời gian
  hành trình chỉ dùng các lượt `COMPLETED`; các lượt mất liên kết vẫn có dữ liệu riêng
  để phân tích thời điểm phát hiện và yêu cầu hủy goal.

Tổng hợp theo mạng, broker, tuyến và loại lệnh:

```bash
python3 src/elevator_robot/elevator_robot/aggregate.py experiment_results
```

Có thể truyền đường dẫn đến một phiên thay cho thư mục gốc. Các phiên cũ thiếu trường
mạng hoặc broker được ghi là `unknown`. Có thể vẽ biểu đồ thời gian robot–thang từ trace
một chuyến với Matplotlib:

```bash
python3 src/elevator_robot/elevator_robot/aggregate.py experiment_results \
  --timeline TRIP_ID --timeline-output /tmp/robot-thang.png
```
