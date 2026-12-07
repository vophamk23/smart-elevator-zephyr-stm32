# Smart Elevator 7-Floor Real-Time Control System (Zephyr RTOS & STM32F407 BKIT ARM4)

> **Trường Đại học Bách Khoa – ĐHQG-HCM** | Khoa Khoa học & Kỹ thuật Máy tính  
> **Môn học:** Hệ thống Nhúng (`CO3053`) – Lớp `L01` – **Nhóm 6** (`HK261`)  
> **GVHD:** Thầy Nguyễn Hòa Hưng

Hệ thống điều khiển thang máy thông minh 7 tầng an toàn thời gian thực trên nền tảng **Zephyr RTOS v4.4.0** và bo mạch **BKIT ARM4 (STM32F407ZGT6)**, tích hợp 7 luồng RTOS tĩnh, máy trạng thái HSM 9 trạng thái, lập lịch hai chiều SCAN/LOOK, mạng **CAN Bus 500 kbps**, màn hình màu **TFT-LCD ILI9341 (FSMC 16-bit)**, hộp đen **EEPROM AT24C512 + DS3231** và phần mềm bản sao số **PC Digital Twin / HIL** (`pc_hil_twin/`).

## Tài liệu & Liên kết nhanh
- **Hướng dẫn sử dụng & kiểm thử chi tiết (User Guide):** [USERGUIDE.md](./USERGUIDE.md)
- **Slide bảo vệ (23 slide):** [Slide_ThangMay_BKIT_Nhom6.pdf](./Slide_ThangMay_BKIT_Nhom6.pdf) | [Slide_ThangMay_BKIT_Nhom6.pptx](./Slide_ThangMay_BKIT_Nhom6.pptx)
- **Poster khoa học khổ A1 (`59.4 × 84.1 cm`):** [Poster_ThangMay_BKIT_Nhom6_A1.png](./Poster_ThangMay_BKIT_Nhom6_A1.png) | [Poster_ThangMay_BKIT_Nhom6_A1.pptx](./Poster_ThangMay_BKIT_Nhom6_A1.pptx)
- **Báo cáo LaTeX hoàn chỉnh (`main.pdf`):** Nhánh [`docs/latex-report`](https://github.com/vophamk23/smart-elevator-zephyr-stm32/tree/docs/latex-report)
- **Video trình diễn thực nghiệm (Demo):** [Google Drive Demo Folder](https://drive.google.com/drive/folders/1rqTZglHb3KSZFi77n9qY4E8tuELwejPt?usp=sharing)
