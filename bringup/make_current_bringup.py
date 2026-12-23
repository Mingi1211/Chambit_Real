#!/usr/bin/env python3
"""양팔만 전류 모드로 켜지는 bringup 파일 3개를 '새로' 만든다 (원본 파일은 건드리지 않음). 김민기 12/17

선배 안내: 기본 bringup은 위치 모드 → 전류 모드 bringup을 새 파일로. 리프트는 위치 제어, 양팔만 전류.
드라이버(dynamixel_hardware_interface)는 운전 중 모드 변경 기능이 없고, 켤 때 xacro의 Operating Mode로 정해짐.
관절 effort 명령은 드라이버가 Goal Current로 바꿔서 보냄 (dxl_to_ros2_cmd_map: effort → "Goal Current").

새로 만드는 파일 (같은 패키지 안, 이름만 다름)
  1) ffw_description/ros2_control/ffw_sg2_rev1_follower/ffw_sg2_follower_current.ros2_control.xacro
     - 팔 14관절: position 명령 인터페이스를 제거하고 effort만 등록
     - 팔 모터 14개(dxl1~7, dxl31~37): Operating Mode 3(위치) → 0(전류), Goal Current만 등록
     - 그리퍼(dxl8, dxl38)·리프트·머리·베이스: 그대로 (위치)
  2) ffw_bringup/config/ffw_sg2_rev1_follower/ffw_sg2_follower_ai_current_controller.yaml
     - 원본 + arm_{l,r}_effort_controller (ForwardCommandController, effort): 토픽 /arm_l_effort_controller/commands 에 7개 값
     - 원본 + gripper_{l,r}_controller (JointTrajectoryController, 그리퍼 관절만, position)
  3) ffw_bringup/launch/ffw_sg2_follower_ai_current.launch.py
     - 원본 launch와 같고, 위 xacro·yaml을 쓰고, 팔 JTC 대신 effort·그리퍼 컨트롤러를 띄움, 시작할 때 팔 초기 자세 이동은 안 함

사용 (로봇 컨테이너 안, ai_worker 소스 폴더 경로를 줌):
  python3 make_current_bringup.py --src /root/ros2_ws/src/ai_worker          # 파일 만들기
  python3 make_current_bringup.py --src /root/ros2_ws/src/ai_worker --remove # 만든 파일 지우기
그다음: colcon build --packages-select ffw_description ffw_bringup → source →
  ros2 launch ffw_bringup ffw_sg2_follower_ai_current.launch.py ros2_control_type:=ffw_sg2_follower_current
"""
import argparse
import os
import re

ap = argparse.ArgumentParser()
ap.add_argument('--src', required=True, help='ai_worker 소스 폴더')
ap.add_argument('--model', default='ffw_sg2_rev1_follower')
ap.add_argument('--remove', action='store_true')
a = ap.parse_args()

XACRO_IN = f'{a.src}/ffw_description/ros2_control/{a.model}/ffw_sg2_follower.ros2_control.xacro'
XACRO_OUT = f'{a.src}/ffw_description/ros2_control/{a.model}/ffw_sg2_follower_current.ros2_control.xacro'
YAML_IN = f'{a.src}/ffw_bringup/config/{a.model}/ffw_sg2_follower_ai_hardware_controller.yaml'
YAML_OUT = f'{a.src}/ffw_bringup/config/{a.model}/ffw_sg2_follower_ai_current_controller.yaml'
LAUNCH_IN = f'{a.src}/ffw_bringup/launch/ffw_sg2_follower_ai.launch.py'
LAUNCH_OUT = f'{a.src}/ffw_bringup/launch/ffw_sg2_follower_ai_current.launch.py'
ARM_DXL = list(range(1, 8)) + list(range(31, 38))           # 오른팔 dxl1~7, 왼팔 dxl31~37
CUR_JOINTS = range(1, 8)                                     # 전류(effort) 관절 번호
# 12/17 실물: 처음엔 Goal Position을 남기고 Goal Current를 '추가'했는데, j7(dxl7, dxl37 = PH42)은 모델 파일에
#   indirect address가 없어 직접 주소로 쓰고, 직접 쓰기는 항목이 붙어 있어야 함 → Goal Current(550)와 Goal Position(564)
#   사이가 떨어져 'Gap detected between items'로 쓰기 설정 전체 실패 → 모터 22개 통신(FastBulkRead -3001)이 깨짐
#   → 전류 모터는 Goal Position을 빼고 Goal Current 하나만 등록 (관절도 effort만)

if a.remove:
    for f in (XACRO_OUT, YAML_OUT, LAUNCH_OUT):
        if os.path.exists(f):
            os.remove(f)
            print('지움:', f)
    raise SystemExit


def must_replace(text, old, new, count=1, what=''):
    """old가 정확히 있어야 바꿈 — 원본 버전이 달라 못 바꾸면 바로 멈춤"""
    if text.count(old) < count:
        raise SystemExit(f'!! 원본에서 못 찾음 ({what}): {old[:80]!r} — 원본 파일 버전 확인 필요')
    return text.replace(old, new)


# ── 1) xacro ─────────────────────────────────────────────────────────────
x = open(XACRO_IN).read()
for side in 'rl':
    for i in CUR_JOINTS:
        pat = rf'(<joint name="arm_{side}_joint{i}">)(.*?)(</joint>)'
        m = re.search(pat, x, re.S)
        if not m:
            raise SystemExit(f'!! arm_{side}_joint{i} 블록을 못 찾음')
        block = m.group(0)
        if re.findall(r'<command_interface name="([^"]+)"', block) != ['position']:
            raise SystemExit(f'!! arm_{side}_joint{i} command interface 상태 확인 필요')
        new_block = block.replace('<command_interface name="position"/>',
                                  '<command_interface name="effort"/>')
        x = x.replace(block, new_block, 1)
for i in ARM_DXL:
    m = re.search(rf'<gpio name="dxl{i}">.*?</gpio>', x, re.S)
    if not m:
        raise SystemExit(f'!! dxl{i} 블록을 못 찾음')
    block = m.group(0)
    new = must_replace(block, '<param name="Operating Mode">3</param>', '<param name="Operating Mode">0</param>', what=f'dxl{i} 모드')
    new = must_replace(new, '<command_interface name="Goal Position"/>',
                       '<command_interface name="Goal Current"/>', what=f'dxl{i} 명령')
    x = x.replace(block, new)
note = '<!-- chambit_real make_current_bringup.py: 양팔 전류 모드 (원본 ffw_sg2_follower.ros2_control.xacro 복사본) -->'
if x.lstrip().startswith('<?xml'):                          # XML 선언은 맨 앞이어야 함 → 그 다음 줄에 표시
    head, rest = x.split('?>', 1)
    x = head + '?>\n' + note + rest
else:
    x = note + '\n' + x
open(XACRO_OUT, 'w').write(x)
print('만듦:', XACRO_OUT)

# ── 2) controller yaml (원본 파일 형식대로 '/**:' 블록을 뒤에 붙임) ─────────
y = open(YAML_IN).read()
y += '\n# ── chambit_real: 양팔 전류 모드용 컨트롤러 ──\n/**:\n  controller_manager:\n    ros__parameters:\n'
for s in 'lr':
    y += f'      arm_{s}_effort_controller:\n        type: forward_command_controller/ForwardCommandController\n'
    y += f'      gripper_{s}_controller:\n        type: joint_trajectory_controller/JointTrajectoryController\n'
for s in 'lr':
    joints = ''.join(f'        - arm_{s}_joint{i}\n' for i in CUR_JOINTS)
    y += f'/**:\n  arm_{s}_effort_controller:\n    ros__parameters:\n      joints:\n{joints}      interface_name: effort\n'
    y += (f'/**:\n  gripper_{s}_controller:\n    ros__parameters:\n      joints:\n        - gripper_{s}_joint1\n'
          f'      command_interfaces:\n        - position\n      state_interfaces:\n        - position\n        - velocity\n'
          f'      allow_partial_joints_goal: true\n')
open(YAML_OUT, 'w').write(y)
print('만듦:', YAML_OUT)

# ── 3) launch ────────────────────────────────────────────────────────────
L = open(LAUNCH_IN).read()
L = must_replace(L, "'ffw_sg2_follower_ai_hardware_controller.yaml'", "'ffw_sg2_follower_ai_current_controller.yaml'", what='yaml')
L = must_replace(L, "default_value='ffw_sg2_follower',", "default_value='ffw_sg2_follower_current',", what='ros2_control_type')
L = must_replace(L, "            'arm_l_controller',\n            'arm_r_controller',\n",
                 "            'arm_l_effort_controller',\n            'arm_r_effort_controller',\n"
                 "            'gripper_l_controller',\n            'gripper_r_controller',\n", what='spawner')
# 시작할 때 팔 초기 자세 이동(팔 JTC 액션)은 없음 → 실행 목록에서 뺌 (리프트·머리·바퀴 조향은 그대로)
L = must_replace(L, "                joint_trajectory_executor_left,\n                joint_trajectory_executor_right,\n", "",
                 what='팔 초기 자세')
L = '# chambit_real make_current_bringup.py: 양팔 전류 모드 bringup (원본 ffw_sg2_follower_ai.launch.py 복사본)\n' + L
open(LAUNCH_OUT, 'w').write(L)
print('만듦:', LAUNCH_OUT)
print('팔 14축 command interface: effort only (position / Goal Position 제거)')
print('다음: cd <ws> && colcon build --packages-select ffw_description ffw_bringup && source install/setup.bash')
print('     팔을 늘어뜨린 자세로 두고(사람이 받쳐 줌) → ros2 launch ffw_bringup ffw_sg2_follower_ai_current.launch.py ros2_control_type:=ffw_sg2_follower_current')
print('     → 바로 arm_node.py 실행 (켜지는 순간 팔 토크 0 = 중력으로 처짐)')
