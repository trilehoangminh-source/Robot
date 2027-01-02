# Docs

| Đường dẫn | Nội dung |
|---|---|
| [`Experiments/`](Experiments/) | Báo cáo từng bước bench J1, bench 3 khớp và UART |
| [`Experiments/data/`](Experiments/data/) | CSV, JSON, log và đồ thị của các báo cáo |
| [`Archive/Host_SPG30E/`](Archive/Host_SPG30E/) | Hình và bản đồ C-Space của thiết kế cũ. **Không dùng kích thước trong các hình này** |

Báo cáo được giữ nguyên nội dung lúc viết, nên đường dẫn trong đó theo cấu trúc cũ:

| Trong báo cáo | Hiện tại |
|---|---|
| `build/<tên file>` | `Docs/Experiments/data/<tên file>` |
| `Readme/Experiments/` | `Docs/Experiments/` |
| `Host/host_computer_spg30e/` | `Host/` |

Dữ liệu đo mới ghi vào `build/` (không commit). Khi báo cáo cần dùng, chép file sang `Experiments/data/`.

Bản backup firmware (`build/*_baseline_*`) và ghi chú chat (`Readme/Context/`) mà báo cáo nhắc tới đã xóa khỏi repo. Lấy lại từ lịch sử Git:

```bash
git checkout e630a57 -- build Readme/Context
```
