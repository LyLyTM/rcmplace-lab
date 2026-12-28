# rcmplace-lab

Census chính xác (exact, bằng `fractions.Fraction`, thư viện chuẩn thuần)
về **đặt vị trí đế robot + cổng trocar cho phẫu thuật nội soi RCM**:
đế và cổng phải đặt ở đâu thì mọi điểm trong vùng phẫu thuật đều tới
được, tỉa không gian tìm kiếm bằng ràng buộc hình học loại bao nhiêu,
multi-start có thoát bẫy cục bộ không, và sai lệch đặt vị trí một bước
lưới phá độ phủ ra sao.

Cảm hứng từ abstract của arXiv:2612.38586 — *Co-Optimization of Robot
Base and Trocar Port Placement for Software-Defined RCM Laparoscopic
Manipulators* (Yoon, Yang, Seo, Won, Choi, Jang, Kim, Hwang, nộp
23/12/2026): điều khiển remote center of motion (RCM) bằng phần mềm
cho phép tay máy nối tiếp đa dụng làm phẫu thuật xâm lấn tối thiểu,
nhưng đế robot và cổng trocar phải đặt khớp hình học robot và vùng
phẫu thuật đích; đặt tay phải chỉnh lặp lại và có điểm đích không tới
được. Framework Base and Port Placement Optimization (BPO) của họ:
(1) thu hẹp không gian ứng viên bằng ràng buộc tầm với hình học,
(2) tối ưu nhiều vị trí khởi tạo song song trên GPU, lặp lại việc xác
định điểm đích cần khoảng cách vai–cổ tay lớn nhất và nhỏ nhất rồi cập
nhật biến đế/cổng, (3) kiểm chứng ứng viên tốt nhất bằng inverse
kinematics toàn thân + kiểm tra va chạm. Đánh giá trên UR3, FR3,
RB-Y1 trong ba kịch bản nội soi: giảm tới 93,9% thể tích không gian
tìm kiếm danh nghĩa, tối ưu chung đạt khả thi IK tại mọi mẫu vùng
phẫu thuật đã đánh giá, toàn pipeline kể cả kiểm chứng khoảng 52 giây
trung bình trên GPU desktop đã thử.

**Lab này không tái lập** hệ thống của bài báo (chỉ đọc abstract). Nó
tự hình thức hoá một thế giới đồ chơi và đếm toàn bộ: vùng đích lưới
3×3 ở độ sâu z=0, cổng trocar ứng viên lưới 3×3 trên mặt z=2, đế robot
ứng viên lưới 5×5 ở z=4. Cổ tay nằm trên đường dụng cụ kéo dài qua
cổng: w = 2p − t. Một điểm đích được *phủ* nếu độ dài dụng cụ
|p−t|²+4 ≤ 9 và khoảng cách vai–cổ tay nằm trong vành khăn
1 ≤ |đế−w|² ≤ 10 (bán kính trong mô hình hoá kỳ dị/tầm với tối thiểu
khi cổ tay trùng hình chiếu vai). Tổng cộng 225 cách đặt, census exact.

## Phát hiện chính

- **Đặt bừa thì tệ, đặt đúng thì hiếm**: độ phủ trung bình trên 225
  cách đặt chỉ 136/225 ≈ 60,4%; phân phối {0:12, 1:20, 2:16, 3:28,
  5:16, 6:28, 7:16, 8:73, 9:16} — không cách đặt nào phủ đúng 4/9
  điểm, và chỉ 16/225 ≈ 7,1% phủ trọn vùng đích.
- **Vách đá tầm với**: tay ngắn hơn một nấc là mất hẳn khả thi — R²=8
  thì tốt nhất chỉ 8/9 và 0 cách đặt trọn vẹn; R²=10 thì 16 cách trọn
  vẹn xuất hiện. Bán kính trong cũng giết: r²=0 có 49 cách trọn vẹn,
  r²=1 còn 16, r²=2 còn 0 (tốt nhất 8/9). Dụng cụ ngắn I²=4 thì tốt
  nhất chỉ phủ 1/9 điểm.
- **Trong thế giới đối xứng này, đặt tuần tự không thua tối ưu chung**
  (cố định cổng trung tâm, cố định đế danh nghĩa, hay đặt tay
  ((1,−1),(1,1)) đều đạt 9/9) — lợi thế của tối ưu chung trong bài
  báo phải đến từ hình học thật bất đối xứng (cánh tay nhiều khớp, va
  chạm toàn thân), không phải từ riêng bài toán phủ điểm. Ngay cả khi
  thu hẹp ứng viên (cổng chỉ ở mảng đông, đế chỉ ở phía nam, đế chỉ ở
  4 góc: 8/36 cách trọn vẹn) vẫn còn nghiệm trọn vẹn.
- **Tỉa hình học rẻ mà giữ được nghiệm**: loại cách đặt đế quá gần
  cổng (khoảng cách ngang² < 2) bỏ 1/5 không gian, giữ 12/16 nghiệm
  trọn vẹn; tỉa mạnh hơn (< 5) bỏ 7/15, giữ 8/16. Abstract báo giảm
  tới 93,9% thể tích — còn lại 61/1000, tức không gian nhỏ đi
  1000/61 ≈ 16,4 lần.
- **Multi-start thoát hết bẫy ở tầm với đủ, kẹt 4/225 khi tay ngắn**:
  leo đồi (độ phủ, rồi tổng khoảng cách vai–cổ tay) từ cả 225 điểm
  khởi tạo đều tới phủ trọn vẹn, trung bình 377/225 ≈ 1,68 bước, tối
  đa 4 bước. Ở R²=8, 221/225 tới cực trị 8/9 nhưng 4 điểm khởi tạo kẹt
  ở 7/9 — đúng loại bẫy mà multi-start song song sinh ra để tránh.
- **Nghiệm trọn vẹn rất mong manh trước sai lệch đặt vị trí**: dịch đế
  hoặc cổng một bước lưới khỏi bất kỳ nghiệm trọn vẹn nào (96 phép
  dịch) thì **0 phép còn trọn vẹn**; độ phủ trung bình tụt xuống
  161/216 ≈ 74,5%, tệ nhất 3/9 (12/96). Kiểm chứng sau đặt / lập kế
  hoạch lại không phải tuỳ chọn.
- **Hai tay máy nới lỏng hẳn**: cặp hai cổng khác nhau, hai đế cách
  nhau ≥ 2 (16.416 cặp) thì 47/114 ≈ 41,2% phủ trọn vẹn hợp nhất, so
  với 16/225 ≈ 7,1% của một tay — thêm một cổng nhân tỉ lệ khả thi
  lên gần 6 lần.
- **Hai cực trị vai–cổ tay không đối xứng**: 176/225 cách đặt thoả
  cực tiểu ≥ r² cho mọi điểm đích nhưng chỉ 73/225 thoả cực đại ≤ R²;
  cả hai phía vành khăn chỉ 24/225, và trừ thêm ràng buộc dụng cụ còn
  đúng 16 nghiệm trọn vẹn. Phía "điểm xa nhất" là phía chặt.
- **Số học abstract**: 3 robot × 3 kịch bản = 9 tổ hợp; 52 giây/tổ hợp
  là 468 giây cho cả lưới đánh giá.

## Chạy

```bash
python3 benchmarks/run_benchmarks.py   # 10 bảng census, ~0,3 giây
python3 -m unittest discover -s tests  # 18 test
```

## English summary

Exact census (stdlib `Fraction` only) of a toy robot-base + trocar-port
placement problem inspired by the abstract of arXiv:2612.38586 (BPO:
geometric pruning, GPU multi-start optimization driven by min/max
shoulder-to-wrist targets, full-body IK + collision verification; up
to 93.9% search-volume reduction, IK-feasible at all samples, ~52 s).
The toy world (3x3 workspace, 3x3 ports, 5x5 bases, wrist = 2p - t,
annulus 1 <= |base-w|^2 <= 10, instrument |p-t|^2+4 <= 9) is enumerated
completely: mean coverage 136/225, only 16/225 placements cover all 9
targets, a reach cliff at R2=8->10 (0 -> 16 full placements), inner
radius r2=2 kills full coverage entirely, sequential/manual placement
matches joint optimization in this symmetric world, pruning base-port
proximity drops 1/5 of the space while keeping 12/16 optima,
multi-start hill-climbing reaches full coverage from all 225 starts
(4/225 trap at 7/9 when the arm is short), one-grid-step placement
error destroys full coverage in 96/96 perturbations, and two arms
raise the full-coverage rate from 16/225 to 47/114.
