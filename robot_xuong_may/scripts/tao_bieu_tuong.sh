#!/usr/bin/env bash
# =====================================================================
#  TẠO BIỂU TƯỢNG "ROBOT MENU" (chạy 1 lần trên Raspberry Pi):
#    bash ~/trungthu/robot_xuong_may/scripts/tao_bieu_tuong.sh
#  Kết quả:
#    * Biểu tượng ROBOT MENU trên màn hình nền + trong menu 🍓 (mục Accessories / Phụ kiện)
#    * Lệnh tắt trong Terminal:  robot   (= vào thư mục dự án + bật .venv)
# =====================================================================
set -e
DIR="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
chmod +x "$DIR/scripts/menu.sh"

if command -v lxterminal >/dev/null 2>&1; then
  EXEC="lxterminal --title=ROBOT-MENU --geometry=100x30 -e bash $DIR/scripts/menu.sh"
  TERM_FLAG=false
else
  EXEC="bash $DIR/scripts/menu.sh"
  TERM_FLAG=true
fi

DESK="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
[ -n "$DESK" ] || DESK="$HOME/Desktop"
APPS="$HOME/.local/share/applications"
mkdir -p "$DESK" "$APPS"

for f in "$DESK/robot-menu.desktop" "$APPS/robot-menu.desktop"; do
  cat > "$f" <<EOF
[Desktop Entry]
Type=Application
Name=ROBOT MENU
Comment=Thử camera, Arduino, nguồn điện; chạy robot
Exec=$EXEC
Icon=utilities-terminal
Terminal=$TERM_FLAG
Categories=Utility;
EOF
  chmod +x "$f"
done
gio set "$DESK/robot-menu.desktop" metadata::trusted true 2>/dev/null || true

if ! grep -q "alias robot=" "$HOME/.bashrc" 2>/dev/null; then
  echo "alias robot='cd $DIR && source .venv/bin/activate'" >> "$HOME/.bashrc"
fi

echo "XONG:"
echo "  * Biểu tượng ROBOT MENU: $DESK/robot-menu.desktop"
echo "  * Menu 🍓 -> Accessories (Phụ kiện) -> ROBOT MENU"
echo "  * Terminal mới: gõ  robot  để vào thư mục dự án + bật .venv"
