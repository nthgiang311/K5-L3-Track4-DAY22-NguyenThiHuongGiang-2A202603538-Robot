# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Nguyễn Thị Hương Giang  ·  MSSV: 2A202603538  ·  Ngày: 08/12/2026

Số liệu lấy từ `src/robot/results.json`, `src/robot/results/*.csv` và `src/robot/results/ground_choice.json`, đều do `python run_all.py all` và `python run_all.py ground ... --out results/ground_choice.json` sinh ra. Phần depth (câu 1–2) là seed 0; sweep LiDAR, sparse và stereo chọn trên seed 0–4, số cuối báo trên seed 5–9.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh (`lsq_depth`): `xyz_median_m` = 0.1503, `xyz_p95_m` = 0.6909 (predictor `noisy`, 69 870 pixel).

- Predictor `noisy` cho depth bị nhân 0,8 và thêm nhiễu 5 %. Không căn chỉnh (`none`), mọi pixel lệch khoảng 20 %, nên AbsRel đúng bằng 0,2000 và chỉ 49,9 % pixel đạt δ1 (tỉ số < 1,25; vì 1/0,8 = 1,25 nằm ngay ranh giới nên khoảng một nửa rơi mỗi bên do nhiễu). Median scaling ước `scale = 1,2671` (gần 1/0,8 = 1,25), gỡ lỗi thang đo: AbsRel giảm còn 0,0419, RMSE từ 1,161 m xuống 0,299 m, δ1 = 1,0. Phần còn lại (~4 %) là nhiễu ngẫu nhiên, không căn chỉnh nào gỡ được.
- Sau căn chỉnh tốt nhất, 95 % điểm 3D sai dưới **0,69 m**, trung vị 0,15 m. AbsRel 4 % nghe nhỏ, nhưng trong cảnh tới 9 m, đuôi p95 gần 0,7 m là đủ để robot va vào vật nếu dựa vào nó để lập kế hoạch đường đi.
- Vì sao phải nhân median khi chấm: giao thức KITTI/monodepth2 so sánh **hình dạng** depth của các mô hình không biết thang đo tuyệt đối (ảnh đơn không chứa thang đo); median scaling loại bỏ lỗi tỉ lệ toàn cục để so công bằng giữa các mô hình.
- Vì sao số sau median scaling không phải độ chính xác khi chạy thật: `scale` được tính từ `median(gt)`, tức dùng chính GT của khung đang chấm, điều robot không có khi chạy. Số dùng được khi triển khai là hàng `none` (AbsRel 0,2000, RMSE 1,161 m), hoặc số sau khi căn bằng một nguồn độc lập như LiDAR thưa (câu 2b).

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

- Predictor `relative` trả inverse depth dạng `a/depth + b`. Hàng `none` lấy `1/pred` làm depth nên sai hoàn toàn (AbsRel 0,7454, δ1 = 0).
- `median` chỉ sửa **một** tỉ lệ, còn `lsq_depth` khớp affine `s·(1/pred) + t` trên depth. Nhưng `1/(a/z + b) = z/(a + b·z)` không phải hàm affine của `z`, nên cả hai để lại sai số hệ thống phụ thuộc khoảng cách (AbsRel 0,1222 và 0,0786; δ1 của `lsq_depth` còn thấp hơn `median` vì phép khớp bình phương tối thiểu ưu tiên giảm sai số ở vật xa có depth lớn).
- `lsq_disparity` khớp `s·pred + t ≈ 1/gt`, đúng với mô hình sinh dữ liệu (affine trên disparity), nên gỡ hết phần hệ thống: AbsRel 0,0397, δ1 = 1,0, ngang hẳn `noisy` sau căn chỉnh (0,0397). Phần còn lại chỉ là nhiễu.
- Mô hình metric (vd. Depth Anything V2 Metric) đã cho depth theo mét: nếu chỉ lệch thang đo thì median scaling (hoặc `lsq_depth`) là đủ, và cần báo cả hàng `none` vì đó là số thật khi không có GT.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, trung bình seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98 | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54 | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76 | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88 | 0.0399 | 0.6944 |

- Giảm từ 91 % xuống 1,88 % pixel, AbsRel chỉ tăng 0,0397 → 0,0399 và `xyz_p95` gần như không đổi (0,693 → 0,694 m). Lý do: chỉ cần ước 2 tham số `s`, `t`, và nhiễu của predictor giả lập độc lập từng pixel, nên vài nghìn điểm (1,88 % ≈ 1 400 pixel) đã đủ cho ước lượng bình phương tối thiểu hội tụ.
- **Mật độ thấp nhất chấp nhận được trên dữ liệu này: 1,88 % (mỗi 24 hàng)**, vì sai khác so với GT dày < 0,001 AbsRel và < 0,002 m ở p95. Khi triển khai mình vẫn nhắm ~3,8 % (mỗi 12 hàng) để có biên an toàn.
- Kết luận có thể không giữ trên dữ liệu thật vì: (1) nhiễu của mô hình thật có tương quan theo vùng (cả một vật bị lệch), nên thêm điểm trên cùng vật không thêm thông tin; (2) điểm LiDAR dồn ở vài vòng quét, có thể chỉ chạm sàn và vật gần, không phủ đủ dải khoảng cách để ước `t`; (3) LiDAR và camera lệch thời gian/hiệu chuẩn, điểm rơi sai pixel ở mép vật. Mật độ tối thiểu phải đo lại, ví dụ trên TUM ở Bước 2d.

## 3. Ngưỡng mặt đường

Trung bình trên seed tuning 0–4 (`results/sweep.csv`; ba chỉ số này không phụ thuộc `eps`):

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

- `threshold` là bề dày lớp quanh mặt phẳng được coi là mặt đường. Tăng ngưỡng thì ôm thêm phần mặt đường dốc/cong (`ground_recall` 0,967 → 1,000), nên bớt các mảnh mặt đường sót lại thành box giả. Đổi lại, chân xe, người và đặc biệt là chướng ngại thấp cao 0,2–0,35 m bị nuốt vào mặt đường: `object_points_lost` tăng 0,027 → 0,129, `low_obstacle_points_lost` tăng 0,229 → 0,980. Ở 0,3 m gần như toàn bộ vật thấp biến mất trước khi gom cụm.
- Với robot phải tránh vật thấp, mình chỉ chấp nhận **threshold ≤ 0,15** (mất 43,9 % điểm vật thấp nhưng vẫn còn đủ điểm để DBSCAN thấy vật); 0,1 an toàn hơn nữa (22,9 %) nhưng để sót 3,4 % điểm mặt đường thành nhiều box giả, F1 tụt còn 0,12–0,23. Ngưỡng 0,3 tuy cho F1 cao nhất là không chấp nhận được.

## 4. DBSCAN và box

- Số box mỗi khung lớn hơn nhiều so với nhãn: cấu hình mặc định (0,15 / 0,6) trên seed 5–9 sinh **38,2 box/khung** trong khi chỉ có **9,2 box nhãn/khung** (fp = 154, tp = 37). Nguyên nhân: (1) cột, tường và chướng ngại thấp không có box nhãn nhưng vẫn thành cụm, nên mọi box trên chúng là false positive; (2) mặt đường hơi cong làm các mảnh mặt đường ngoài lớp `threshold` thành cụm nhỏ; (3) ở xa, điểm thưa nên một vật bị tách thành nhiều cụm; (4) tường dài bị cắt thành nhiều đoạn.
- DBSCAN **gộp** hai vật khi khoảng cách giữa chúng < `eps` (hai xe đỗ sát nhau, người đứng cạnh xe, hoặc chân vật dính với mảnh mặt đường sót lại nối chúng với nhau). DBSCAN **tách** một vật khi khoảng cách giữa các vòng quét trên vật > `eps`, nhất là ở xa hoặc khi vật bị che một phần. Ví dụ trên seed 0–4 ở threshold 0,1: `eps` 0,4 cho 34,0 box/khung nhưng `eps` 0,6 cho 82,2 box/khung vì eps lớn gom các điểm mặt đường lẻ đủ `min_points` để thành cụm; còn ở threshold 0,3, tăng eps 0,4 → 0,8 giảm 21,6 → 14,6 box/khung vì các mảnh của cùng một vật được nối lại.
- Mật độ LiDAR giảm theo khoảng cách: khoảng cách giữa hai tia kề nhau ≈ `r·Δθ`, tăng tuyến tính theo `r`. Vì vậy `eps` nên tăng **tỉ lệ với khoảng cách**, ví dụ `eps(r) = max(eps₀, k·r·Δθ)` với Δθ là độ phân giải góc dọc, để vật xa không bị vỡ, còn vật gần giữ `eps` nhỏ để không gộp hai vật sát nhau.
- Box thẳng trục (yaw = 0) ôm ô tô xoay và chỉ thấy hình chữ L nên IoU thấp (`mean_iou` chỉ ~0,49), đó là lý do ngưỡng ghép là BEV IoU 0,3.

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

Cấu hình 32/7 được chọn vì có `xyz_p95` nhỏ nhất (0,6845 m) trong các cấu hình độ phủ ≥ 0,8 trên seed 0–4. `numDisparities = 16` phủ nhiều hơn (0,92) nhưng giới hạn `z_min = f·B/16 = 1,56 m`, nên vật gần hơn bị đo sai (AbsRel 0,074–0,083); 48 giảm độ phủ còn 0,845 vì phải bỏ dải ảnh trái rộng hơn. Với 32, `z_min = 207,8·0,12/32 = 0,78 m`, đủ cho cảnh này.

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

- Ảnh không kết cấu hỏng vì SGBM tìm điểm tương ứng bằng cách so khối pixel dọc hàng; trên mặt màu phẳng, mọi khối dọc hàng gần như giống nhau, chi phí khớp phẳng nên disparity được chọn gần như ngẫu nhiên (hoặc bị lan từ mép vật qua thành phần làm trơn P1/P2). Kết quả: AbsRel tăng từ 0,0428 lên 0,2884 và `xyz_p95` từ 0,67 m lên 4,73 m, dù độ phủ vẫn 0,77 — tức SGBM tự tin trả sai chứ không báo "không khớp".
- Trên TUM, `linear` có RMSE thấp hơn `nearest` ở cả 3 mật độ (vd. 1 %: 0,127 so với 0,145 m) nhưng `xyz_p95` cao gần gấp đôi (0,262 so với 0,142 m). Nội suy tuyến tính làm mượt nên giảm sai số trung bình bình phương trên vùng phẳng, nhưng tại mép vật nó bắc cầu giữa tiền cảnh và hậu cảnh, tạo các điểm "bay" nằm giữa không trung — sai số lớn ở đuôi. `nearest` luôn lấy một giá trị có thật của một trong hai mặt, nên sai đuôi nhỏ hơn.
- Robot nên tin **`xyz_p95`** (đuôi sai số theo mét): va chạm hoặc lập kế hoạch sai đến từ điểm sai nhiều nhất ở mép vật, không phải từ sai số trung bình. Do đó với robot, `nearest` an toàn hơn `linear`.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| F1 cao nhất trên seed 0–4, báo seed 5–9 (tham khảo, không chọn) | 0.3 | 0.8 | 0.4933 | 0.8043 | 0.6116 | 0.9237 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.15 | 0.4 | 0.2283 | 0.6304 | 0.3353 | 0.4547 |

- **Thiết lập chọn: `threshold = 0.15`, `eps = 0.4`** (số seed 5–9 lấy từ `results/ground_choice.json`, mean IoU 0,5016, 25,4 box/khung).
- **Tiêu chí, chỉ dùng seed tuning 0–4:** lấy F1 cao nhất trong các cấu hình có `low_obstacle_points_lost ≤ 0,5`, vì robot phải tránh vật thấp và vật thấp không có box nhãn nên F1 không phạt việc xoá chúng. Trên seed 0–4: threshold 0,2 và 0,3 bị loại (mất 58,7 % và 98,0 % điểm vật thấp); với threshold 0,15, `eps = 0,4` có F1 0,308 cao nhất (so với 0,219 ở eps 0,6 và 0,241 ở eps 0,8) và ít box giả nhất (23,6 box/khung); threshold 0,1 chỉ đạt F1 tối đa 0,231.
- Cấu hình F1 cao nhất (0,3 / 0,8) đạt F1 0,6116 trên seed 5–9 nhưng mất **92,4 %** điểm vật thấp, tức robot "không thấy" gần hết chướng ngại thấp — không chấp nhận được. Cấu hình chọn giữ F1 0,3353 (cao hơn mặc định 0,3122, precision tăng từ 0,194 lên 0,228, ít box giả hơn: 25,4 so với 38,2 box/khung), đổi lại recall giảm 0,804 → 0,630 vì `eps` nhỏ làm vật xa bị vỡ.
- **Rủi ro khi chuyển sang dữ liệu thật (KITTI/VinFast):** mặt đường thật không phải một mặt phẳng (dốc, lề đường, vỉa hè cao 10–20 cm), nên một mặt phẳng RANSAC toàn cục với ngưỡng 0,15 m sẽ hoặc sót nhiều mảnh đường ở xa (box giả) hoặc nuốt lề đường và vật thấp. Ngoài ra mật độ điểm và nhiễu cảm biến khác dữ liệu tổng hợp, nên `eps = 0,4` cố định có thể làm vỡ vật xa nhiều hơn. Cần tách mặt đường theo vùng (như Patchwork++) và `eps` tăng theo khoảng cách, rồi chọn lại tham số trên một tập khung thật tuning riêng.

## Bonus (nếu làm)

Không làm.

## Dùng AI

Dùng Claude (Claude Code) để đọc README, viết code TODO 1–9, chạy test/thí nghiệm và soạn nháp báo cáo. Mọi số trong báo cáo lấy từ `results.json` / `results/*.csv` do code chạy ra, không sửa tay.
