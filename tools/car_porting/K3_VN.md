# Kia K3 Việt Nam — MADS trên nền openpilot 1.0

Đây là mã thử nghiệm cho Kia K3 Việt Nam (2022), chưa xác nhận thực tế trên xe sau nâng cấp MADS. Các tệp nhị phân đi kèm bản phát hành vẫn giữ nguyên; khi triển khai lên comma four cần biên dịch lại `libparams_c` và nạp firmware Panda tương ứng với các cờ an toàn mới.

## Phạm vi thay đổi và cấu hình MADS

Trong phần **Driving** trên giao diện Mici (comma four), hệ thống cung cấp hai tùy chọn (chỉ hiển thị khi nhận dạng đúng Kia K3 Việt Nam và cho phép đổi bất cứ lúc nào openpilot đang không kích hoạt lái `not engaged`, tự động nạp lại tiến trình onroad giống nút `enable openpilot`):

1. **K3 MADS** (`K3LfaEnabled`, mặc định tắt `0`): Kích hoạt chế độ tách rời giữ làn ngang (MADS) và điều khiển dọc (SCC gốc).
2. **MADS brake mode** (`K3MadsBrakeMode`, mặc định `0` — **Remain active**): Chọn hành vi giữ làn khi đạp phanh theo phong cách sunnypilot:
   - **Remain active (`0`, mặc định)**: Tiếp tục giữ làn ngang ngay cả khi người lái đang đạp phanh.
   - **Pause (`1`)**: Tạm ngưng mô-men lái ngang (`latActive = False`, Panda thu hồi `controls_allowed` tạm thời) trong suốt thời gian đạp phanh, hiển thị `MADS / Brake paused` mà không phát âm báo hủy lặp lại; khi nhả phanh và xe vẫn đang lăn bánh ở số D thì tự động khôi phục giữ làn.
   - **Disengage (`2`)**: Hủy hoàn toàn MADS ngay khi đạp phanh; nhả phanh không tự bật lại.

Nhánh nhận dạng K3 Việt Nam qua firmware chính xác của EPS, camera, radar và các bản tin CAN bắt buộc (`0x391`, `0x367`, `0x421`, `0x4f1`, `0x340`, `0x485`). Bộ kiểm tra loại trừ cấu hình `fixed`, nhận dạng gần đúng (`fuzzyFingerprint`), xe khác, chế độ thụ động và chế độ openpilot điều khiển ga/phanh. Tùy theo chế độ phanh được chọn, `card.py` gán `safetyParam` chuyên biệt cho Panda (`K3_LFA = 1024`, `K3_LFA | K3_MADS_PAUSE = 3072`, hoặc `K3_LFA | K3_MADS_DISENGAGE = 5120`) để cả Panda và `selfdrived` luôn đồng nhất tuyệt đối.

| Tình huống | Hành vi trong mã điều khiển MADS |
|---|---|
| Xe chạy ở D (`vEgo > 0.3 m/s`, không dừng, không đạp phanh), nhấn phím LFA (`0x391` bit 4) | Bật ngay tại sườn nhấn phím LFA độc lập với SCC. Người lái tự điều khiển ga/phanh (HUD hiển thị `MADS / Manual speed`, vạch đường và vô lăng chuyển xanh). |
| Đang chạy MADS, người lái bấm `SET` / `RES` bật SCC gốc | Chuyển liền mạch sang kết hợp **MADS + SCC** (HUD hiển thị tốc độ đặt `MAX`). |
| Đang tắt MADS, người lái bấm `SET` / `RES` bật SCC gốc hợp lệ | Bật đồng thời cả **SCC + MADS** giữ làn. |
| Đang chạy **MADS + SCC**, người lái bấm nút `CANCEL` của Cruise | Hủy SCC (trả quyền kiểm soát tốc độ cho người lái), **MADS vẫn giữ làn liền mạch**. |
| Đang chạy **MADS + SCC** hoặc chỉ **MADS**, người lái đạp phanh | SCC tắt (nếu đang bật); MADS xử lý theo chế độ đã chọn: giữ lái (**Remain active**), tạm ngưng lúc phanh rồi tự khôi phục khi nhả (**Pause**), hoặc hủy hẳn (**Disengage**). |
| Bấm phím LFA lần thứ hai khi MADS đang hoạt động (kể cả khi đang phanh hoặc đang chạy SCC) | Tắt giữ làn MADS ngay tại sườn nhấn (nhả phím không tự bật lại). Nếu SCC đang chạy, SCC gốc vẫn tiếp tục duy trì tốc độ mà không bị openpilot gửi lệnh hủy. Bấm ngắn phím LFA lần nữa sẽ bật lại giữ làn MADS. |
| Xe giảm tốc về dừng hẳn (`standstill` / `!vehicle_moving`), rời số D, phanh tay, lỗi EPS/CAN hoặc mất heartbeat Panda | **Hủy hoàn toàn MADS** (kể cả khi đang tạm ngưng ở chế độ Pause). Khi xe đi tiếp phải bấm lại phím LFA hoặc bật lại SCC. |
| Bật nguồn Cruise Main nhưng chưa bấm `SET` / `RES` hoặc LFA | Không tự bật MADS. |
| Bật xi-nhan chuyển làn | Giữ nguyên hành vi chuyển làn mặc định của openpilot 1.0. |

## Đối chiếu dữ liệu phanh và nút LFA

Mã dùng tín hiệu `BCM_PO_11.LDA_BTN`, CAN 0, địa chỉ `0x391`, bit 4 (50 Hz). Trong qlog sunnypilot `2026.002.002` (`6a17f75`, `MadsSteeringMode = 0`) của xe K3:
- Từ giây 56,450 đến 60,951, xe phanh giảm tốc từ 88,1 xuống 52,1 km/h. Cả 46 mẫu đoạn này đều duy trì giữ làn ngang trong khi SCC đã tắt, với 44 mẫu `torqueOutputCan` khác 0.
- Trên mã K3 MADS hiện tại, ở chế độ mặc định **Remain active**, cả `K3Lfa`, `selfdrived`, `controlsd` và tầng C của Panda đều cho phép duy trì mô-men lái giới hạn theo lực tay tài xế (`max_torque = 255`, `TorqueDriverLimited`) xuyên suốt quá trình phanh, đồng thời khóa chặt lệnh `CLU11` (`0x4f1`) resume khi SCC không hoạt động.
- Ở chế độ **Pause**, Panda thu hồi `controls_allowed` ngay khi có cờ phanh `TCS13.DriverOverride == 2` (chặn mọi mô-men khác 0 ở tầng phần cứng), `controlsd` đưa `CC.latActive = False` và đặt lại bộ điều khiển mô-men để tránh tích lũy sai số, sau đó tự cấp quyền lái lại ngay khi nhả phanh nếu xe chưa dừng hẳn và chưa bị hủy.

## Khi người lái tự chỉnh vô lăng

K3 MADS sử dụng `steerOverride` của openpilot và giới hạn mô-men theo lực tay tài xế (`apply_driver_steer_torque_limits` và `TorqueDriverLimited` trong Panda). Khi tài xế tác động lực lên vô lăng, MADS chuyển sang `State.overriding` và tự trở lại `State.enabled` khi tài xế thả nhẹ tay; nếu bấm hủy LFA, dừng xe hoặc mất quyền Panda trong lúc đang chỉnh hướng, MADS sẽ tắt hẳn và không tự bật lại.

## Tinh chỉnh vào cua và chống ôm vạch bụng cua (Live Tuning)

Khi nhận dạng đúng Kia K3 Việt Nam, hệ thống áp dụng đồng thời hai lớp hiệu chỉnh cho cả chế độ chạy MADS lẫn chạy SCC gốc:

1. **Chuẩn hóa trục cơ sở `wheelbase = 2,70 m`**: Cập nhật đúng thông số khung gầm Kia K3 (BD) thay cho `2,80 m` của cấu hình `KIA_FORTE` dùng chung, giúp `VehicleModel` tính đúng độ cong đo được từ góc vô lăng và tránh việc bộ PID bơm dư mô-men kéo xe sát vào bụng cua.
2. **Bộ giữ khoảng hở vạch bụng cua đối xứng 2 chiều (`K3 curve margin` — khóa `K3CurveMarginMode`, mặc định `1` — `normal`)**:
   - Đọc trực tiếp trên luồng nền của `controlsd` mỗi `0,2 giây` (**Live Tuning** — bấm đổi trên màn hình `Settings → Driving` có hiệu lực ngay lập tức mà không cần khởi động lại tiến trình hay tắt máy):
     - **`off` (`0`)**: Tắt bộ bù quỹ đạo cua (chỉ giữ `wheelbase = 2,70 m`) để đối chiếu A/B trực tiếp trên đường.
     - **`normal` (`1`, mặc định)**: Kết hợp 3 cơ chế bảo vệ đối xứng trái/phải từ `10,8–108 km/h`: (a) Giữ khoảng hở vạch bụng cua kể cả trên đường/ngã tư không có vạch sơn trắng (`laneLineProbs` thấp nhưng hành lang làn ảo `2,15–4,45 m` ổn định); (b) **Bảo vệ rìa đường/bó vỉa gần nhất (`min(laneLines, roadEdges)` + dự báo trước `3–4,7 m`, giới hạn theo nửa bề rộng làn)** — giữ khoảng cách `< 1,08 m` với rìa làn / `< 1,22 m` với bó vỉa cứng mà không bị tường rào bên trong vỉa hè che khuất; (c) **Hỗ trợ trả lái thoát cua (`unwind_trim`)** khi góc vô lăng thực tế trả chậm hơn độ cong mục tiêu sát rìa bụng cua.
     - **`strong` (`2`)**: Tăng ngưỡng giữ khoảng cách rìa làn lên `< 1,16 m` / bó vỉa `< 1,32 m` và tăng lực hỗ trợ trả lái thoát cua cho các ngã rẽ đô thị gắt.
   - Bộ bù đối xứng hoàn toàn giữa cua trái và cua phải, tự động triệt tiêu về `0` khi đi trong ngõ hẹp cân đối hai bên, không làm gắt thêm khi xe đã đánh lái sang hướng ngược với rìa gần, và ngắt ngay khi chuyển làn ở tốc độ cao hoặc người lái tác động lực lên vô lăng.
3. **Dự đoán trước hướng rẽ theo xi-nhan ở tốc độ thấp (`Turn Desire < 32,2 km/h`)**:
   - Khi chạy dưới `20 mph` (`32,2 km/h`) trên Kia K3 và MADS/giữ làn đang hoạt động, bật xi-nhan trái hoặc phải trước ngã rẽ sẽ phát xung `Desire.turnLeft` / `Desire.turnRight` trực tiếp vào mạng `driving_policy` của `modeld` (tự động phát lại xung nếu bật xi-nhan sớm trước khi tới giao lộ và chặn nếu cảnh báo điểm mù BSM đang sáng), giúp AI chủ động nhìn trước và bám vào làn đường hướng rẽ mà vẫn duy trì lớp bảo vệ không cạ bó vỉa bụng cua.

## Thu thập log trực tiếp qua Internet (1 chạm trên màn hình + Comma Connect)

Hệ thống tự động ghi nhật ký chẩn đoán K3 không chặn vòng lặp thời gian thực 100 Hz ([k3_diag.py](../../openpilot/selfdrive/car/k3_diag.py)) theo đồng thời hai kênh:

1. **Tự động lưu vào `qlog.zst` trên Comma Connect**: Mọi sự kiện nhấn phím vô lăng (`lkas`, `SET`, `RES`, `CANCEL`), chuyển trạng thái MADS (`ENGAGE`, `ACTIVE`, `PAUSED`, `CANCEL`, `REFUSE`), trạng thái/lỗi Panda và thông số cách vạch bụng cua trái/phải (`k3_mads_diag`, `k3_curve_diag`) đều được phát qua `cloudlog` vào `qlog.zst`.
2. **Nút 1 chạm `send K3 log` trong `Settings → Driving`**:
   - Khi xe đang không kích hoạt lái (`not engaged`) và comma four có Wi-Fi hoặc 4G/Hotspot, bấm **`send K3 log`** trên màn hình sẽ tải ngay gói JSON chẩn đoán gọn nhẹ (đã loại bỏ VIN, GPS và mã định danh cá nhân) lên HTTPS và hiển thị mã ngắn 5–9 ký tự ngay trên màn hình (ví dụ: `paste.rs/K3VNM`).
   - Trên máy tính, chỉ cần chạy lệnh dưới đây với mã ngắn (hoặc đọc trực tiếp từ `qlog.zst` / SSH) để xem toàn bộ phân tích MADS và quỹ đạo cua:

```sh
python -m tools.car_porting.k3_fetch_log K3VNM
python -m tools.car_porting.k3_fetch_log --ssh comma@192.168.1.50
python -m tools.car_porting.k3_fetch_log qlog.zst
```

## Chạy kiểm thử và phát lại ngoại tuyến

Chạy từ thư mục gốc trong môi trường phát triển của dự án:

```sh
python -m tools.car_porting.k3_log parked-rlog.zst
python -m tools.car_porting.k3_mads_replay sunny-qlog.zst
python -m tools.car_porting.k3_mads_replay sunny-qlog.zst --taps 22
python -m tools.car_porting.k3_mads_replay sunny-qlog.zst --taps 22 58
python -m tools.car_porting.k3_curve_study
python -m tools.car_porting.k3_lfa_replay drive.zst --firmware-log same-car.zst --taps 8 14 20 22 --brake-mode remain
python -m tools.car_porting.k3_lfa_replay drive.zst --firmware-log same-car.zst --taps 8 14 20 22 --brake-mode pause
python -m tools.car_porting.k3_lfa_replay drive.zst --firmware-log same-car.zst --taps 8 14 20 22 --brake-mode disengage
python -m unittest openpilot.selfdrive.car.tests.test_k3_lfa tools.car_porting.test_k3_curve_study tools.car_porting.test_k3_mads_replay
python -m unittest opendbc.safety.tests.test_hyundai_k3
```

## Kết quả kiểm chứng phần mềm

- **Biên dịch firmware Panda STM32H7 (`arm-none-eabi-gcc -Werror`)**: Thành công ra tệp ELF chưa ký (`471.360` byte), không có cảnh báo hay lỗi biên dịch.
- **Kiểm thử an toàn Panda toàn bộ hệ thống (`opendbc/safety/tests`)**:
  - Lượt UBSan: `3.993` ca kiểm thử (`402` ca bỏ qua), `0` lỗi.
  - Lượt đo độ bao phủ (`gcovr --fail-under-line=100 --fail-under-branch=100`): Đạt tuyệt đối **100% dòng (`3.048 / 3.048`)** và **100% nhánh (`1.792 / 1.792`)**.
  - Bản biên dịch C chế độ `release=True`: Đạt `11 / 11` ca kiểm thử Panda K3 MADS.
- **Kiểm thử đơn vị Python & khóa cấu hình C++ `Params`**:
  - Xác nhận khóa `K3LfaEnabled` và `K3MadsBrakeMode` (mặc định `0`) biên dịch và đọc/ghi chính xác qua `libparams_c`.
  - Toàn bộ `48 / 48` ca kiểm thử đơn vị (`test_k3_lfa`, `test_k3_mads_replay`, `test_k3_curve_study`, `test_hyundai_k3`) và `ruff check` đều đạt `0` lỗi.
