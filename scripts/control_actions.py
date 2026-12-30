"""Fixed host commands for the ET3 control panel. No user-entered shell strings."""
from pathlib import Path
import shlex
import shutil

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'src/lidar/localization/config/et3.yaml'
LOGS = ROOT / '.logs'
CAMERA = './scripts/camera-pipeline.sh'
MONITOR = './scripts/camera-dashboard.sh'
MAPPER = './scripts/lidar-capture.sh'
ASSIST = './scripts/gicp-assist.sh'
CAL = './scripts/camera_calibration.py'
HAND = './scripts/camera-lidar-calibration.sh'
CONTAINER = './scripts/container.sh'

# Group titles, operating notes, and label/argv pairs.
PAGES = {
    '相机与监控': [
        ('相机检测', '海康相机或 ROS 2 图像输入，运行车辆识别、跟踪和坐标投影。', [
            ('启动检测', [CAMERA, 'start']), ('重启检测', [CAMERA, 'restart']),
            ('检测状态', [CAMERA, 'status']), ('停止检测', [CAMERA, 'stop'])]),
        ('融合监控', '打开原有 Qt 窗口，查看相机画面、点云地图与目标标记。', [
            ('打开监控', [MONITOR, 'start']), ('监控状态', [MONITOR, 'status']),
            ('关闭监控', [MONITOR, 'stop'])]),
        ('相机工具', '更换模型或更新源码后可单独编译和验证。', [
            ('编译相机', [CAMERA, 'build']), ('跟踪与投影测试', [CAMERA, 'test']),
            ('模型校验', ['./scripts/verify-models.sh'])])],
    '建图与定位': [
        ('激光雷达建图', '进入采图窗口后开始扫描，退出前请先保存地图。', [
            ('打开建图', [MAPPER, 'start']), ('建图状态', [MAPPER, 'status']),
            ('检查点云', [MAPPER, 'check']), ('检查建图节点', [MAPPER, 'check-mapper']),
            ('停止建图', [MAPPER, 'stop'])]),
        ('GICP 辅助配准', '在配准窗口中调整初始位姿并检查对齐结果。', [
            ('辅助配准', [ASSIST, 'start']), ('配准窗口状态', [ASSIST, 'status']),
            ('关闭配准', [ASSIST, 'stop'])]),
        ('站位同步', '选择已有的站位 JSON 文件，确认后写入对应配置。', [
            ('更新 GICP 初值', ['./scripts/station_config.py', '--skip-camera']),
            ('同步站位与外参', ['./scripts/station_config.py'])])],
    '标定工具': [
        ('相机内参', '请先停止相机检测，采集完整棋盘图像后再求解。', [
            ('标定状态', [CAL, 'status']), ('采集棋盘', [CAL, 'capture']),
            ('求解内参', [CAL, 'intrinsics'])]),
        ('参考点外参', '拍照后在标定配置中填入至少 4 个场地坐标，再按顺序点选。', [
            ('拍摄参考图', [CAL, 'reference']), ('求解外参', [CAL, 'extrinsics']),
            ('导入标定', [CAL, 'import'])]),
        ('相机与雷达手眼标定', '采集时保持棋盘固定，按空格保存配对，按 Q 结束并自动求解。', [
            ('手眼状态', [HAND, 'status']), ('配对采集', [HAND, 'capture']),
            ('重新求解', [HAND, 'solve'])])],
    '检查与测试': [
        ('部署检查', '检查当前工程的挂载、串口配置以及本地模型文件。', [
            ('部署检查', ['./scripts/verify-deploy.sh']), ('模型校验', ['./scripts/verify-models.sh']),
            ('系统状态', ['./start.sh', 'status'])]),
        ('容器管理', '编译 ROS 工作空间，或打开已加载 Noetic 环境的终端。', [
            ('编译工程', [CONTAINER, 'build']), ('容器终端', [CONTAINER, 'shell']),
            ('停止容器', [CONTAINER, 'stop'])]),
        ('回归测试', '使用合成场景或虚拟串口，不向真实设备发送测试数据。', [
            ('全链路测试', [CONTAINER, 'test']), ('虚拟串口测试', [CONTAINER, 'test-serial']),
            ('跟踪与投影测试', [CAMERA, 'test']), ('内外参测试', ['/usr/bin/python3', 'tests/camera_calibration.py']),
            ('手眼测试', ['/usr/bin/python3', 'tests/camera_lidar_calibration.py'])])],
}
ACTIONS = {name: args for groups in PAGES.values() for _, _, row in groups for name, args in row}
ACTIONS.update({label: ['./start.sh', action] for label, action in
                [('一键启动', 'start'), ('重启', 'restart'), ('停止链路', 'stop')]})
ACTIONS['更新授权'] = ['./scripts/radar_auth.py', '--save']
ACTIONS['清除授权'] = ['./scripts/radar_auth.py', '--forget']
ACTIONS['启动雷达驱动'] = ['./scripts/radar-driver.sh', 'up']
ACTIONS['恢复雷达网络'] = ['./scripts/radar-driver.sh', 'net-up']
CONFIRM = {
    '停止建图': '未保存的地图将丢失。请先在建图窗口保存地图。',
    '停止容器': '将停止 et3 和 camera 容器，容器中的任务会中断。请先保存数据。',
    '配对采集': '将停止宿主相机检测，采集结束后自动求解并写入手眼标定结果。',
    '重新求解': '将分别使用最新的棋盘和雷达 CSV，覆盖手眼标定结果。请核对采集批次。',
    '求解内参': '将使用现有棋盘图像重新计算并写入内参。',
    '拍摄参考图': '保存新照片会替换原有的外参参考图。',
    '求解外参': '点选参考点并求解后将更新外参与合并标定文件。',
    '导入标定': '将根据当前标定数据重新生成合并标定文件。',
    '更新 GICP 初值': '将按所选站位更新 et3.yaml 中的 GICP 初值。',
    '同步站位与外参': '将先更新 GICP 初值，再根据手眼标定更新相机外参。',
    '清除授权': '将从当前用户的登录密钥环删除 ET3 保存的密码。下次需要授权时将恢复手动输入。',
    '启动雷达驱动': '将配置雷达网络、启动驱动并检查真实点云。已保存授权时自动使用。',
    '恢复雷达网络': '将配置雷达网卡和直连路由。已保存授权时自动使用。',
}

FILES = {
    '全局配置': CONFIG, '相机配置': ROOT / 'src/camera/pipeline/config/camera_pipeline.yaml',
    '标定配置': ROOT / 'src/camera/calibration/config/laboratory.yaml',
    '操作手册': ROOT / 'RUN2.md', '地图目录': LOGS / 'lidar_capture',
    '标定结果': ROOT / 'src/camera/calibration/data', '手眼数据': LOGS / 'camera_lidar_calib',
    '日志目录': LOGS, '截图目录': LOGS / 'control/screenshots',
}
STREAMS = {
    '视觉检测': 'camera/pipeline.log', '雷达与融合': 'live/launch.log',
    '相机与无线电': 'live/camera_radio.log', '建图窗口': 'live/lidar_capture.log',
    '辅助配准': 'live/gicp_assist.log', '监控窗口': 'live/camera_dashboard.log',
    '工程编译': 'live/build.log', '相机编译': 'camera/build.log',
    '仿真 · 点云': 'tests/pipeline.log', '仿真 · GICP': 'tests/gicp.log',
    '仿真 · 融合': 'tests/fusion.log',
}


def command(name, mode, no_build=False, headless=False, no_camera=False):
    argv = ACTIONS[name].copy()
    if name in ('一键启动', '重启'):
        if mode not in ('camera_radio', 'camera_lidar'):
            raise ValueError('请先检查全局配置中的 fusion.input_mode')
        if no_build:
            argv.append('--no-build')
        if headless:
            argv.append('--headless')
        if no_camera and mode == 'camera_lidar':
            argv.append('--no-camera')
    return argv


def terminal_command(argv):
    # A login shell is unnecessary. Keep errors visible until the user closes the terminal.
    prefix = ['gnome-terminal', '--'] if shutil.which('gnome-terminal') else ['x-terminal-emulator', '-e']
    return prefix + ['bash', '-c',
            shlex.join(argv) + '; echo; read -r -p "按回车关闭窗口…"']
