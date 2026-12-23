from pathlib import Path
import re

root = Path('/root/ros2_ws/src/ai_worker')
model = 'ffw_sg2_rev1_follower'
b = root / 'ffw_bringup'

x = root / 'ffw_description/ros2_control' / model / 'ffw_sg2_follower_current.ros2_control.xacro'
y = b / 'config' / model / 'ffw_sg2_follower_ai_current_controller.yaml'
l = b / 'launch/ffw_sg2_follower_ai_current.launch.py'

def v2(p):
    return p.with_name(p.name.replace('_current', '_current_v2'))

# 양팔에서 위치 명령만 제거
def arm(m):
    block = m.group()
    if block.startswith('<joint'):
        old, keep = 'position', 'effort'
    else:
        old, keep = 'Goal Position', 'Goal Current'
        if '<param name="Operating Mode">0</param>' not in block:
            raise SystemExit('Operating Mode 확인 필요')

    if re.findall(r'<command_interface name="([^"]+)"', block) != [old, keep]:
        raise SystemExit(block.splitlines()[0])

    return block.replace(f'<command_interface name="{old}"/>', '')

s, n = re.subn(
    r'<joint name="arm_[lr]_joint[1-7]">.*?</joint>|<gpio name="dxl3?[1-7]">.*?</gpio>',
    arm, x.read_text(), flags=re.S
)

if n != 28:
    raise SystemExit('팔 14관절과 모터 14개 확인 필요')

launch = l.read_text().replace(y.name, v2(y).name)
launch = launch.replace('ffw_sg2_follower_current',
                        'ffw_sg2_follower_current_v2')

if v2(y).name not in launch:
    raise SystemExit('yaml 경로 확인 필요')

files = {v2(x): s, v2(y): y.read_text(), v2(l): launch}

for path, data in files.items():
    if path.exists() and path.read_text() != data:
        raise SystemExit(f'기존 파일 보호 {path}')

for path, data in files.items():
    if not path.exists():
        with path.open('x') as f:
            f.write(data)

print('OK 14 arms effort only')
