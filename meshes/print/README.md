# In 3D MIPI v3

Bộ in cho **Anycubic Kobra X** (bàn 260 × 260, ACE đổi màu, đầu 0.4).

- `MIPI_v3_print.3mf`: project mở thẳng bằng Anycubic Slicer Next. Có 6 plate, mỗi plate một loại nhựa và một màu. Màu và filament của từng chi tiết đã gán sẵn; support chỉ bật cho những chi tiết cần.
- `stl/`: từng chi tiết đã xoay sẵn theo hướng in, nằm trên z = 0, đơn vị mm. Tên file là `<plate>_<màu>_<chi tiết>.stl`.
- `parts.json`: hướng đặt, diện tích overhang, kích thước, màu, plate của từng chi tiết, kèm khối lượng và thời gian slicer tính cho từng plate.
- `build_print_v3.py`: script sinh lại toàn bộ thư mục từ STL trong `meshes/cad` và `meshes/urdf_v3`.

## Thông số in

0.20 mm Standard, 4 wall, infill 20 % grid. Support dạng tree (auto), góc 45°, chỉ mọc từ bàn in. Brim auto. PETG dùng preset "Timory" của bạn; lốp dùng TPU 95A "Tinori".

| Slot | Nhựa | Màu |
|---|---|---|
| 1 | PETG trắng | `#E6E3DB` |
| 2 | PETG cam | `#FF5C14` |
| 3 | PETG đen | `#141417` |
| 4 | PETG xám | `#4D5259` |
| 5 | TPU đen | `#101010` |

## Plate

| Plate | Chi tiết | Nhựa | Khối lượng | Thời gian |
|---|---|---|---|---|
| 1 | Shell_Center, SidePlate_L, SidePlate_R | PETG trắng | 116 g | 5 h 38 m |
| 2 | Thigh ×2, Shin ×2, WheelHub ×2 | PETG trắng | 65 g | 2 h 23 m |
| 3 | Lid, HipRing ×2, Switch_Cap | PETG cam | 20 g | 1 h 21 m |
| 4 | Visor, Rear_Inlay, UpperLink ×2 | PETG đen | 16 g | 47 m |
| 5 | Deck | PETG xám | 7 g | 22 m |
| 6 | WheelTire ×2 | TPU | 26 g | 45 m |
| | **Tổng** | | **250 g** | **≈ 11 h 17 m** |

Khối lượng gồm cả support và brim. Plate 1 và 2 có thể gộp nếu bạn bấm arrange theo màu, vì cùng màu trắng.

## Hướng đặt

Script không dùng tính năng tự lật của slicer: tính năng đó chỉ tìm hướng ít support, có thể đặt lớp in vuông góc với lực và làm chi tiết dễ gãy theo lớp. Các chi tiết chịu lực bị khóa một trục đứng theo hướng lực. Script chỉ chọn mặt nào úp xuống trên trục đó: ít overhang nhất, rồi đến diện tích tiếp xúc bàn lớn nhất. Riêng chi tiết không chịu lực thì được chọn tự do.

| Chi tiết | Đặt thế nào | Lý do |
|---|---|---|
| Thigh, Shin, UpperLink | nằm phẳng trong mặt phẳng chân | lực uốn của chân nằm trong mặt phẳng này, nên chạy dọc sợi nhựa và không kéo tách các lớp |
| SidePlate L/R | mặt ngoài úp xuống | tấm chịu lực từ hip trong mặt phẳng của nó; mặt ngoài phẳng và nhẵn; support chỉ ở khung snap loa và gờ bên trong |
| WheelHub, WheelTire, HipRing | nằm phẳng, trục bánh đứng | vòng tròn đều, không cần support; lực hướng kính nằm trong mặt lớp |
| Shell_Center | nằm nghiêng, mặt bên úp xuống | overhang khoảng 1 040 mm², các hướng khác từ 3 500 đến 11 000 mm²; support khoảng 20 g |
| Lid | dựng đứng trên cạnh trước | mặt trên vồng, úp xuống thì cần support dưới cả mặt (khoảng 4 700 mm² overhang), dựng đứng chỉ khoảng 90 mm²; có brim giữ |
| Visor | mặt trong úp xuống | mặt ngoài nằm trên, đẹp nhất |
| Rear_Inlay | mặt trong úp xuống | mặt ngoài nằm trên |
| Deck | đáy úp xuống | phẳng, không support |
| Switch_Cap | tự do | chi tiết nhỏ, không chịu lực |

Nếu muốn mặt trên của Lid bóng hơn và chấp nhận support, xoay lại trong slicer. Đó là chi tiết duy nhất mà hai yêu cầu "ít support" và "đẹp" kéo về hai hướng khác nhau.

## Sinh lại

```bash
"C:\Program Files\KiCad\10.0\bin\python.exe" meshes/print/build_print_v3.py
```

Script cần numpy và Anycubic Slicer Next cài ở `C:\Program Files\AnycubicSlicerNext`. Nó sẽ:

1. Xoay và xuất STL.
2. Gọi slicer nạp các chi tiết kèm slot filament.
3. Tự xếp chi tiết theo hàng, cách nhau 15 mm, để brim và support không chạm nhau.
4. Ghép thành 6 plate.
5. Cho slicer cắt thử tất cả các plate để kiểm tra.

Thư mục `slicer/` là chỗ làm việc tạm và không nằm trong git.
