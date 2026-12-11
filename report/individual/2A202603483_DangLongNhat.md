# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

Đặng Long Nhật · MSSV `2A202603483` · Bản tham khảo do Codex thực hiện.

Môi trường gồm Python 3.12.16, NumPy 2.3.5 và mô phỏng 2D trên CPU. Mã lời giải dùng để chạy có fingerprint `c8b556a6d369`. Thí nghiệm chạy một lần sau khi ghi hai dự đoán lúc 16:41:15 ICT ngày 11/12/2026. [Kết quả JSON](../../src/robot/results.json) · [Ma trận A](../../src/robot/results/matrix.csv) · [Bản đồ pha B](../../src/robot/results/phase.csv) · [Nhật ký lệnh](../../src/robot/results/runs.csv)

## 0. Dự đoán và kết quả

**A · Dự đoán đã ghi**

> Codex dự đoán trên 5 seed tuning ở v_ref=0,6 m/s, A* làm mượt với l_d=0,6 m sẽ được chọn, tới đích ít nhất 4/5 lượt và nhanh hơn A* thô ở cùng l_d vì cắt tắt giảm chiều dài đường và số góc gấp.

Tại l_d = 0,6 m, A* làm mượt mất trung bình 13,350 s ở hai lượt tới đích, so với 14,000 s của A* thô trên cùng hai seed. Phần dự đoán về thời gian đúng. Ba lượt còn lại va chạm ở cả hai biến thể, nên mức 4/5 và cấu hình được chọn đều sai. Runner chọn A* làm mượt tại l_d = 0,3 m với 5/5 lượt tới đích và thời gian trung bình 13,580 s trên tuning.

**B · Dự đoán đã ghi**

> Codex dự đoán trên 5 seed tuning bám tâm hành lang ở v_ref=0,6 m/s, W=0,6 m thì l_d=0,4 m có nhiều lượt tới đích hơn l_d=1,0 m. Với W từ 1,2 m, l_d=1,0 m đạt ít nhất 4/5 vì hành lang rộng hơn dung nạp sai lệch khi cắt góc.

Dự đoán đúng ở các ô đã nêu. Tại W = 0,6 m, l_d = 0,4 m tới đích 5/5 lượt, còn l_d = 1,0 m va chạm 5/5. Tại W = 1,2, 1,4 và 1,6 m, l_d = 1,0 m đều đạt 5/5 lượt trên tuning. Mục 3 đối chiếu mức sai lệch khi đi chéo qua góc với khoảng hở còn lại cho tâm robot.

## 1. Tay máy và lưới chiếm chỗ

Với l₁ = 0,4 m và l₂ = 0,3 m, miền với tới của đầu tay là vành khuyên 0,1 ≤ r ≤ 0,7 m. Trong 200 điểm mẫu của `arm`, có 117 điểm thuộc vành khuyên và IK giải được đúng 117 điểm. Sai số vị trí FK lớn nhất qua cả hai nhánh khuỷu là 3,78 × 10⁻¹⁶ m.

Tại (x, y) = (0,5 m, 0,2 m), định luật cos cho cos(q₂) = (0,5² + 0,2² − 0,4² − 0,3²)/(2 × 0,4 × 0,3) = 1/6. Hai nghiệm (q₁, q₂) theo radian là (0,962026, −1,403348) khi khuỷu lên và (−0,201013, 1,403348) khi khuỷu xuống. Thế từng nghiệm vào FK cho lại vị trí đích.

Bán kính làm phồng 0,25 m bằng 5 ô ở độ phân giải 0,05 m. Với vật cản một ô đủ xa mép lưới, các độ lệch nguyên thỏa Δi² + Δj² ≤ 25. Đếm theo Δi cho 11 + 2 × (9 + 9 + 9 + 7 + 1) = **81 ô**, tính cả ô gốc.

## 2. Thí nghiệm A · Planner × khoảng nhìn trước

Phòng 10 × 10 m, 10 vật cản, v_ref = 0,6 m/s và năm seed tuning cho mỗi cấu hình. Mỗi ô ghi **số lượt tới đích / số lượt va chạm / thời gian trung bình của các lượt tới đích (s)**. Thời gian lập kế hoạch và độ cong lớn nhất là trung vị trên năm bản đồ, mỗi planner tạo một đường trên mỗi seed rồi dùng lại đường đó khi đổi l_d.

| Planner | l_d = 0,3 m | l_d = 0,6 m | l_d = 1,0 m | Lập kế hoạch (ms) | Độ cong lớn nhất (m⁻¹) |
| --- | --- | --- | --- | ---: | ---: |
| A* | 5 / 0 / 14,140 | 2 / 3 / 14,000 | 2 / 3 / 14,975 | 1,547 | 13,517 |
| A* + làm mượt | 5 / 0 / 13,580 | 2 / 3 / 13,350 | 2 / 3 / 14,550 | 9,633 | 2,275 |
| RRT* | 5 / 0 / 13,700 | 3 / 2 / 15,333 | 2 / 3 / 14,550 | 212,115 | 2,660 |
| RRT* + làm mượt | 5 / 0 / 13,680 | 3 / 2 / 15,317 | 2 / 3 / 14,550 | 218,125 | 2,542 |

**Eval với cấu hình đã chọn** là A* + làm mượt, l_d = 0,3 m và v_ref = 0,6 m/s. Robot tới đích **5/5 lượt**, va chạm 0 lượt. Thời gian tới đích trung bình là **13,980 s**, CTE RMS trung vị **0,018 m** và khoảng hở nhỏ nhất **0,044 m**. CTE là khoảng cách từ tâm robot đến đường tham chiếu tại từng bước. [Số đo gốc](../../src/robot/results/matrix.csv)

Trên cùng năm phòng tuning, A* thô mở rộng trung vị 193 ô và mất 1,547 ms, còn RRT* tạo trung vị 971 nút và mất 212,115 ms. Hai bộ đếm đo công việc riêng của từng thuật toán. RRT* tiếp tục lấy mẫu, kiểm tra cạnh và nối lại cây sau khi tìm được đường. Với A*, cắt tắt giảm chiều dài đường trung vị từ 8,079 xuống 7,463 m và giảm đỉnh độ cong trung vị từ 13,517 xuống 2,275 m⁻¹. Ở l_d = 0,3 m, thời gian đến đích trung bình giảm 0,560 s trên năm lượt tới đích.

Trên seed tuning `13022174924849136567` với đường A* thô và v_ref = 0,6 m/s, ở l_d = 0,6 m khoảng hở nhỏ nhất là −0,015 m và robot chạm vật cản sau 1,250 s. Với cùng đường và l_d = 0,3 m, khoảng hở nhỏ nhất là 0,048 m và robot tới đích sau 11,800 s. Chạy lại riêng đường này bằng `plan(random_world(seed), "astar", seed)` và `navigate(..., lookahead=0.6)` cho thấy tại bước tiếp xúc, tâm robot cách vật cản gần nhất 0,185 m, trong khi điểm chiếu gần nhất trên đường cách vật cản 0,262 m. Lấy 0,185 − 0,200 ≈ −0,015 m cho khoảng hở của mép robot. Số đo phù hợp với việc bám cắt góc sang phía vật cản. Nếu bám đúng đỉnh độ cong hình học 13,508 m⁻¹ mà giữ 0,6 m/s, cần |ω| = v|κ| ≈ 8,10 rad/s, vượt giới hạn 2 rad/s. Bộ bám phải giảm tốc hoặc đi theo cung khác.

## 3. Thí nghiệm B · Bản đồ pha hành lang

Đường tham chiếu là tâm hành lang, v_ref = 0,6 m/s. Bảy cột giữa ghi số lượt tới đích trên 5 seed tuning theo l_d (m). Eval chỉ chạy l_d đã chọn cho mỗi W.

| W (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | l_d chọn (m) | Eval tới đích | Thời gian eval TB (s) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 | 19,090 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 | 18,820 |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 | 18,640 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 2 | 0 | 1,0 | 5/5 | 18,430 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 | 18,370 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 | 18,370 |

Trong lưới đã đo, biên của vùng **tới đích 5/5** gần đúng là l_d ≤ W − 0,2 m. Mỗi lần tăng W thêm 0,2 m thì giá trị l_d lớn nhất đạt 5/5 tăng một bước quét 0,2 m. Ở W = 1,0 m, l_d = 0,8 m đạt 5/5, l_d = 1,0 m đạt 1/5 và bốn lượt va chạm. Ô W = 1,6 m, l_d = 1,4 m nằm ở mép lưới đo, nên giới hạn phía trên của hàng đó chưa được xác định. [Bảng từng lượt](../../src/robot/results/phase.csv)

**Hình học ở góc.** Xét góc đổi hướng 90° và một dây cung cắt từ nhánh vào sang nhánh ra. Lấy hai đầu cách đỉnh góc bằng nhau và độ dài dây cung xấp xỉ l_d. Tại trung điểm dây, khoảng lệch khỏi tâm hành lang là l_d/(2√2). Với robot bán kính 0,2 m và W = 1,0 m, tâm có thể lệch tối đa W/2 − 0,2 = 0,3 m. Khi l_d = 0,8 m, lệch minh họa 0,283 m nằm trong giới hạn. Khi l_d = 1,0 m, lệch minh họa 0,354 m vượt giới hạn. Robot mô phỏng chuyển động theo cung, cập nhật đích mỗi 0,05 s và giới hạn tốc độ thay đổi ω ở 6 rad/s². Phép tính dây cung giải thích xu hướng và cho một ước lượng tại góc đối xứng.

`choose` ưu tiên tỷ lệ tới đích, sau đó mới so thời gian trung bình của lượt tới đích. Vì vậy, l_d chọn tăng từ 0,4 đến 1,2 m khi W tăng từ 0,6 đến 1,4 m. Tại W = 1,6 m, l_d = 1,2 m và 1,4 m cùng 5/5 trên tuning, với 19,260 s và 19,380 s tương ứng. Mức 1,2 m nhanh hơn ở điều kiện đó nên được giữ. Cả sáu cấu hình đã chốt đạt 5/5 trên eval.

**Kiểm tra độ nhạy theo góc.** Góc lớn hơn có thể làm hẹp vùng đạt 5/5. Chạy bổ sung trên năm seed tuning, v_ref = 0,6 m/s, thay dải góc 60–110° bằng 100–115°. Cả ba cấu hình dưới đây vẫn đạt 5/5, nhưng khoảng hở giảm ở hai cấu hình. Phép thử này đánh giá ba ô biên đã chọn, trong khi lưới của bảng pha giữ nguyên.

| W (m) | l_d (m) | Tới đích ở 100–115° | Khoảng hở min gốc (m) | Khoảng hở min ở 100–115° (m) |
| ---: | ---: | ---: | ---: | ---: |
| 0,8 | 0,6 | 5/5 | 0,043 | 0,046 |
| 1,0 | 0,8 | 5/5 | 0,064 | 0,033 |
| 1,2 | 1,0 | 5/5 | 0,075 | 0,032 |

Chạy đoạn kiểm bổ sung bằng `python -` trong `src/robot`.

```python
import json
from pathlib import Path
from robot_lab.experiments import score
from robot_lab.solution import navigate
from robot_lab.world import corridor_world

seeds = json.loads(Path("results.json").read_text(encoding="utf-8"))["seeds"]["tuning"]
for width, lookahead in ((0.8, 0.6), (1.0, 0.8), (1.2, 1.0)):
    rows = []
    for seed in seeds:
        world = corridor_world(seed, width, turn_deg=(100.0, 115.0))
        path = world.centerline.copy()
        path[0], path[-1] = world.start[:2], world.goal
        rows.append(score(world, path, navigate(world, path, lookahead=lookahead)))
    print(width, lookahead, sum(r["success"] for r in rows),
          min(r["min_clearance"] for r in rows))
```

## 4. Giới hạn

1. Mỗi ô có năm seed. B chỉ quét W = 0,6–1,6 m và l_d = 0,2–1,4 m ở bước 0,2 m. Đổi góc, tốc độ hoặc lấy mẫu dày hơn có thể dịch biên.
2. A lập kế hoạch trên bản đồ biết trước với biên 0,25 m, B bám tâm hành lang. Các kết quả vòng kín này chưa đo sai số dựng bản đồ từ LiDAR.
3. Mô phỏng là robot tròn bán kính 0,2 m, unicycle 20 Hz với giới hạn v, ω và gia tốc. Va chạm tính theo khoảng cách tại các trạng thái rời rạc. Trượt bánh, nhiễu pose và trễ truyền lệnh nằm ngoài mô hình đã đo.

Diffuser của Janner và cộng sự khử nhiễu lặp để sinh quỹ đạo. Một planner sinh đường có độ cong thấp và giữ khoảng hở lớn hơn có thể đổi thứ hạng của A ở cùng v_ref và l_d. Với B, nếu giữ tâm hành lang và bộ điều khiển hiện tại thì kết quả vẫn phụ thuộc hình học và giới hạn quay đã đo. Khi đổi đường, cần kiểm khoảng hở theo bán kính robot, độ cong và bằng chạy vòng kín trước khi so lại ranh giới. [Janner và cộng sự, ICML 2022](https://proceedings.mlr.press/v162/janner22a.html)

## Tái lập

Từ gốc fork, vào thư mục nhánh và chạy verifier trên bộ kết quả đã ghi.

```sh
cd src/robot
python -m pip install -r requirements.txt
python -m pytest -q
python verify.py --rerun
```

Nhật ký ghi `predict A` và `predict B` trước `arm`, `matrix`, `phase`. Runner tạo 60 lượt tuning và 5 lượt eval ở A, 210 lượt tuning và 30 lượt eval ở B. Thời gian lập kế hoạch đo bằng đồng hồ nên verifier loại hai trường thời gian này khi so bản chạy lại.

`python verify.py --rerun` đạt **43/43 mục**. Kết quả chạy lại tay máy, ma trận A và bản đồ pha B khớp trong dung sai của verifier. Pytest có 16 bài đạt và một mục bonus được bỏ qua.

## Ghi nhận hỗ trợ

Codex triển khai 7 nhóm TODO, viết hai dự đoán trước khi chạy, thực hiện thí nghiệm và soạn báo cáo này từ các tệp máy sinh. Phạm vi dùng AI trong bài nộp cá nhân theo thông báo của Key Coach. [Quy tắc nhánh Robot](../../src/robot/RULES.md#dùng-ai-và-trao-đổi-bài)
