# state.py - trạng thái toàn cục dùng chung (tương ứng các biến extern trong mouse.h).
# Module dùng làm "namespace": các module khác import state as st rồi đọc / ghi st.cx, st.click...
from config import EAST, GOAL_X1, GOAL_Y1, GOAL_X2, GOAL_Y2

CLICK_GOTO = 7                 # Giá trị click khi đang chạy GOTO (goto_target.h).

click = 0                      # 0 rảnh, 1 khám phá, 3 chạy nhanh, 4/5/6 test, 7 goto
cx = 1                         # Ô logic hiện tại: cx = hàng (NORTH -> cx-1), cy = cột (EAST -> cy+1)
cy = 1
heading = EAST

goal_x1, goal_y1 = GOAL_X1, GOAL_Y1
goal_x2, goal_y2 = GOAL_X2, GOAL_Y2

saved_map_available = False
fast_run_ready = False
robot_pose_valid = False       # cx, cy, heading đúng là chỗ robot đang đứng
planned_path = ""              # Chuỗi F / L / R từ ô xuất phát tới đích

goto_target_x = 0              # Ô đích của GOTO, 0 = không có
goto_target_y = 0
