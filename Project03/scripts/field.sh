#!/usr/bin/env bash
# 실습 노트북에서 실물 PCB 로봇 주행을 준비하고 실행하는 명령 모음
#
#   field.sh sync      저장소를 받아 final_project 패키지·지도·BT·RViz 설정을 작업 공간에 두고 빌드
#   field.sh transport serial|wifi
#                      ESP32와 노트북을 잇는 방식 선택. serial은 USB 케이블(기본), wifi는 UDP. 바꾼 뒤 field.sh flash
#   field.sh setwifi   ESP32가 붙을 Wi-Fi(폰 핫스팟)의 이름·비밀번호와 Agent IP(이 노트북)를 sdkconfig에 넣음
#   field.sh setip     펌웨어 sdkconfig의 Agent IP를 이 노트북 IP로 바꿈 (IP를 주면 그 값)
#   field.sh flash     펌웨어 main/ 파일을 덮어쓰고 빌드·플래시 (Wi-Fi 설정이 든 sdkconfig는 유지)
#   field.sh calib <명령>  보정 명령을 /calib 토픽으로 보내고 답을 보여 줌 (Agent가 떠 있어야 함. serial 모드의 보정 방법)
#                      status(바퀴 count·pose·turn·dist·속도·PWM), show, zero, yaw, deadband, kp, ki, save 등
#   field.sh monitor   (wifi 모드만) USB 시리얼 모니터. 보정 명령(show, sign, motor, front, yaw, deadband, kp, ki, zero, save)
#   field.sh check     Agent를 띄워 /scan, /odom이 들어오는지와 주기를 확인
#   field.sh map       맵핑 실행 (slam_toolbox). 폰 앱(PhoneNav)도 연결됨, PHONE=0이면 폰 연결 없이
#   field.sh savemap   맵핑 중인 지도를 final_map으로 저장하고 저장소 사본에도 복사
#   field.sh nav       저장한 final_map으로 자율주행 실행. 폰 앱도 연결됨
set -euo pipefail

REPO_URL=${REPO_URL:-https://github.com/Nedian0Brien/Robotics-202035152.git}
BRANCH=${BRANCH:-feat/final-project}
REPO_DIR=${REPO_DIR:-$HOME/Robotics-202035152}
WS=${WS:-$HOME/robot_navigation/colcon_ws}
FW=${FW:-$HOME/robot_navigation/firmware/esp32}
IDF_ACTIVATE=${IDF_ACTIVATE:-$HOME/.espressif/tools/activate_idf_v5.5.5.sh}
SRC=$REPO_DIR/Project03/robot_navigation
STAMP=$(date +%y%m%d-%H%M%S)
BACKUP=$HOME/robot_navigation/backups/field-$STAMP

say() { printf '\n== %s\n' "$*"; }
die() { printf '\n!! %s\n' "$*" >&2; exit 1; }

# ROS 명령은 이 스크립트를 실행한 터미널의 환경(.bashrc의 ROS_DOMAIN_ID, RMW, PATH)을 그대로 쓴다.
# SSH로 돌릴 때는 바깥에서 한 번만 감싼다: ssh -t edu 'bash -ic "~/Robotics-202035152/Project03/scripts/field.sh sync"'
ros_env() {
    [ -n "${ROS_DISTRO:-}" ] || die "ROS 환경이 없음. ROS를 설정한 터미널(.bashrc)에서 실행"
    if [ -f "$WS/install/setup.bash" ]; then
        set +u
        # shellcheck disable=SC1091
        source "$WS/install/setup.bash"
        set -u
    fi
}

# ESP-IDF는 ROS 변수가 없는 깨끗한 환경에서 실행 (수업의 idfsh와 같은 이유)
idf() {
    [ -f "$IDF_ACTIVATE" ] || die "ESP-IDF 설정 파일이 없음: $IDF_ACTIVATE"
    env -i HOME="$HOME" USER="${USER:-}" TERM="${TERM:-xterm}" LANG="${LANG:-C.UTF-8}" \
        PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
        bash -c "source '$IDF_ACTIVATE' >/dev/null && cd '$FW' && $*"
}

port() {
    local p=${ESP_PORT:-}
    [ -n "$p" ] || p=$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1 || true)
    [ -n "$p" ] || die "ESP32 USB 포트가 없음. 보드를 USB로 연결"
    echo "$p"
}

# 덮어쓰기 전에 원래 파일을 backups/에 남김
backup() {
    local f=$1
    [ -e "$f" ] || return 0
    mkdir -p "$BACKUP"
    cp -a "$f" "$BACKUP/$(echo "$f" | sed "s#^$HOME/##; s#/#__#g")"
}

copy_in() {
    local from=$1 to=$2
    if [ -e "$to" ] && cmp -s "$from" "$to"; then
        return 0
    fi
    backup "$to"
    cp "$from" "$to"
    echo "  $to"
}

# 지금 펌웨어 설정의 전송 방식: serial(USB) 또는 udp(Wi-Fi)
transport_mode() {
    if grep -q '^CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y' "$FW/sdkconfig" 2>/dev/null; then echo serial; else echo udp; fi
}

# 시리얼 모드에서 Agent가 USB 포트를 쥐고 있으면 플래시가 섞이므로 먼저 끄게 함
port_free() {
    local p=$1 pids
    pids=$(fuser "$p" 2>/dev/null || true)
    [ -z "$pids" ] || die "$p 를 다른 프로그램(PID$pids)이 쓰는 중. 맵핑·주행·Agent를 끈 뒤 다시"
}

agent_ip() { grep -E '^CONFIG_MICRO_ROS_AGENT_IP=' "$FW/sdkconfig" | cut -d'"' -f2 || true; }
# ESP32가 Wi-Fi로 붙으므로 Wi-Fi 인터페이스의 주소를 먼저 씀. 유선 랜이 기본 경로여도 그 주소를 고르지 않음.
# Wi-Fi 주소가 없으면 기본 경로 주소, 그다음 hostname -I (Tailscale·Docker 주소를 피하려고 마지막에 둠)
my_ip() {
    local ip="" dev
    for dev in /sys/class/net/*; do
        [ -d "$dev/wireless" ] || continue
        ip=$(ip -4 -o addr show dev "$(basename "$dev")" 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)
        [ -n "$ip" ] && break
    done
    [ -n "$ip" ] || ip=$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i = 1; i < NF; i++) if ($i == "src") print $(i + 1)}' || true)
    [ -n "$ip" ] || ip=$(hostname -I 2>/dev/null | awk '{print $1}' || true)
    echo "$ip"
}


cmd_sync() {
    say "저장소 받기 ($BRANCH)"
    if [ -e "$REPO_DIR/.git" ]; then
        git -C "$REPO_DIR" fetch origin "$BRANCH"
        git -C "$REPO_DIR" checkout "$BRANCH"
        git -C "$REPO_DIR" pull --ff-only origin "$BRANCH" || die "저장소에 로컬 변경이 있어 갱신하지 못함: $REPO_DIR"
    else
        git clone -b "$BRANCH" "$REPO_URL" "$REPO_DIR"
    fi
    git -C "$REPO_DIR" log --oneline -1

    say "final_project 패키지 연결"
    mkdir -p "$WS/src"
    local pkg=$WS/src/final_project
    if [ -e "$pkg" ] && [ ! -L "$pkg" ]; then
        mkdir -p "$BACKUP"
        mv "$pkg" "$BACKUP/final_project"
        echo "  기존 폴더를 $BACKUP/final_project 로 옮김"
    fi
    ln -sfn "$SRC/colcon_ws/src/final_project" "$pkg"
    echo "  $pkg -> $(readlink "$pkg")"

    say "지도·BT·RViz 설정 복사 (README의 cp 단계)"
    local d f
    for d in map behavior_trees rviz; do
        mkdir -p "$WS/$d"
        for f in "$SRC/colcon_ws/$d"/*; do
            [ -f "$f" ] && copy_in "$f" "$WS/$d/$(basename "$f")"
        done
    done

    say "colcon build"
    ros_env
    (cd "$WS" && colcon build --symlink-install --packages-select final_project)
    ros_env

    say "확인"
    if ros2 pkg prefix micro_ros_agent >/dev/null 2>&1; then echo "  micro_ros_agent 있음"; else echo "  !! micro_ros_agent 없음"; fi
    ros2 pkg prefix final_project >/dev/null 2>&1 && echo "  final_project 빌드됨" || echo "  !! final_project를 찾지 못함"
    [ -f "$WS/map/final_map.yaml" ] && echo "  final_map 있음" || echo "  final_map 없음: field.sh map 후 field.sh savemap"
}


cmd_transport() {
    local mode=${1:-}
    [ -f "$FW/sdkconfig" ] || die "sdkconfig가 없음: $FW/sdkconfig"
    case "$mode" in
        serial)
            [ "$(transport_mode)" = serial ] && { echo "이미 serial"; return 0; }
            # Wi-Fi 항목은 serial 빌드에서 sdkconfig에서 빠지므로 따로 보관했다가 wifi로 돌아갈 때 되살림
            cp "$FW/sdkconfig" "$FW/sdkconfig.wifi"
            sed -i 's/^CONFIG_MICRO_ROS_ESP_NETIF_WLAN=y/# CONFIG_MICRO_ROS_ESP_NETIF_WLAN is not set/; s/^# CONFIG_MICRO_ROS_ESP_UART_TRANSPORT is not set/CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y/' "$FW/sdkconfig"
            cp "$SRC/firmware/esp32/app-colcon.meta.serial" "$FW/app-colcon.meta"
            ;;
        wifi)
            [ "$(transport_mode)" = udp ] && { echo "이미 wifi"; return 0; }
            backup "$FW/sdkconfig"
            if [ -f "$FW/sdkconfig.wifi" ]; then
                cp "$FW/sdkconfig.wifi" "$FW/sdkconfig"
            else
                sed -i 's/^CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y/# CONFIG_MICRO_ROS_ESP_UART_TRANSPORT is not set/; s/^# CONFIG_MICRO_ROS_ESP_NETIF_WLAN is not set/CONFIG_MICRO_ROS_ESP_NETIF_WLAN=y/' "$FW/sdkconfig"
                echo "  sdkconfig.wifi가 없어 Wi-Fi 이름·비밀번호를 다시 넣어야 함: field.sh setwifi"
            fi
            rm -f "$FW/app-colcon.meta"
            ;;
        *) die "field.sh transport serial|wifi (지금: $(transport_mode))" ;;
    esac
    say "micro-ROS 라이브러리를 새 전송 방식으로 다시 빌드하도록 지움 (다음 flash가 몇 분 더 걸림)"
    idf "idf.py clean-microros" >/dev/null
    echo "전송 방식 -> $mode. field.sh flash로 올림"
}


cmd_setwifi() {
    [ -f "$FW/sdkconfig" ] || die "sdkconfig가 없음: $FW/sdkconfig"
    local ssid pass ip
    read -r -p "Wi-Fi 이름(SSID, 폰 핫스팟 이름): " ssid
    read -r -s -p "Wi-Fi 비밀번호: " pass
    echo
    [ -n "$ssid" ] || die "SSID가 비어 있음"
    case "$ssid$pass" in *'"'*|*'\'*) die "SSID·비밀번호에 큰따옴표나 역슬래시가 있으면 sdkconfig에 넣을 수 없음" ;; esac
    ip=$(my_ip)
    backup "$FW/sdkconfig"
    SSID="$ssid" PASS="$pass" IP="$ip" python3 - "$FW/sdkconfig" <<'EOF'
import os, re, sys
path = sys.argv[1]
text = open(path).read()
values = {'CONFIG_ESP_WIFI_SSID': os.environ['SSID'], 'CONFIG_ESP_WIFI_PASSWORD': os.environ['PASS']}
if os.environ['IP']:
    values['CONFIG_MICRO_ROS_AGENT_IP'] = os.environ['IP']
for key, value in values.items():
    line = f'{key}="{value}"'
    text, n = re.subn(rf'^{key}=.*$', lambda m: line, text, flags=re.M)
    if n == 0:
        sys.exit(f'{key} 항목이 sdkconfig에 없음')
open(path, 'w').write(text)
EOF
    echo "Wi-Fi -> $ssid, Agent IP -> $(agent_ip). field.sh flash로 다시 올려야 적용됨"
    echo "노트북이 이 Wi-Fi에 붙은 상태에서 실행해야 Agent IP가 맞음 (지금 노트북 IP: ${ip:-없음})"
}


cmd_setip() {
    [ -f "$FW/sdkconfig" ] || die "sdkconfig가 없음: $FW/sdkconfig"
    local ip=${1:-$(my_ip)}
    [ -n "$ip" ] || die "이 노트북 IP를 찾지 못함. field.sh setip <IP>"
    backup "$FW/sdkconfig"
    sed -i.bak "s/^CONFIG_MICRO_ROS_AGENT_IP=.*/CONFIG_MICRO_ROS_AGENT_IP=\"$ip\"/" "$FW/sdkconfig" && rm -f "$FW/sdkconfig.bak"
    echo "Agent IP -> $(agent_ip). field.sh flash로 다시 올려야 적용됨"
}


cmd_flash() {
    [ -f "$FW/sdkconfig" ] || die "Wi-Fi 설정이 든 sdkconfig가 없음: $FW/sdkconfig"
    [ -d "$SRC/firmware/esp32/main" ] || die "저장소가 없음. 먼저 field.sh sync"

    say "펌웨어 main/ 덮어쓰기 (sdkconfig 유지)"
    local f
    for f in main.cpp calib.h CMakeLists.txt; do
        copy_in "$SRC/firmware/esp32/main/$f" "$FW/main/$f"
    done

    local console
    console=$(grep -E '^CONFIG_ESP_CONSOLE_UART_NUM=' "$FW/sdkconfig" | cut -d= -f2 || true)
    if [ "$console" != "0" ]; then
        echo "  !! 콘솔이 UART0이 아님(CONFIG_ESP_CONSOLE_UART_NUM=${console:-없음}). 보정 명령을 받지 못함"
    fi

    if [ "$(transport_mode)" = udp ]; then
        local aip mip
        aip=$(agent_ip)
        mip=$(my_ip || true)
        echo "  sdkconfig Agent IP: $aip / 이 노트북 IP: ${mip:-?}"
        if [ -n "$mip" ] && [ "$aip" != "$mip" ]; then
            echo "  !! 두 IP가 다름. 같은 Wi-Fi라면 field.sh setip 후 다시 flash"
        fi
    else
        echo "  전송 방식: USB 시리얼 (보정 콘솔 없음)"
    fi

    say "빌드·플래시"
    local p
    p=$(port)
    port_free "$p"
    idf "idf.py build && idf.py -p '$p' flash"
    echo "완료. 연결 확인은 field.sh check"
}


cmd_monitor() {
    [ "$(transport_mode)" = udp ] || die "serial 모드에서는 USB 시리얼을 micro-ROS가 써서 보정 콘솔이 없음. 보정하려면 field.sh transport wifi 후 flash"
    local p
    p=$(port)
    cat <<'EOF'
보정 명령 (입력 후 Enter, 나가기 Ctrl+])
  show                    현재 값
  zero                    pose·turn·dist를 0으로 (보정 시험 전에)
  sign FL|RL|FR|RR 1|-1   손으로 앞으로 밀었을 때 count가 줄면 -1
  motor L|R 1|-1          앞으로 가라는데 그쪽 바퀴가 뒤로 돌면 -1
  front 0-359             RViz에서 앞 물체가 앞에 찍히도록 LiDAR 정면 각도
  yaw 0.5-1.5             제자리 한 바퀴 뒤 새 값 = 지금 yaw × (로그 turn ÷ 실제 회전각)
  deadband 0-150          저속에서 바퀴가 안 돌면 올림
  kp / ki                 속도 PI 게인
  save                    지금 값을 보드에 저장 (재부팅 뒤 유지)
  reset                   기본값으로 되돌리고 저장값 삭제
1초마다 나오는 로그: count(바퀴별), pose, turn(누적 회전), dist(누적 거리), 목표·측정 속도, PWM
EOF
    idf "idf.py -p '$p' monitor"
}


cmd_check() {
    ros_env
    local started=""
    if [ "$(transport_mode)" = serial ]; then
        if ! pgrep -f "micro_ros_agent serial" >/dev/null; then
            local p
            p=$(port)
            say "Agent 시작 (USB 시리얼 $p, 921600bps)"
            setsid ros2 run micro_ros_agent micro_ros_agent serial --dev "$p" -b 921600 > /tmp/field_agent.log 2>&1 < /dev/null &
            started=$!
            echo "  로그: /tmp/field_agent.log. 보드는 접속에 실패하면 3초 뒤 스스로 재부팅해 다시 붙음"
        fi
    elif ! pgrep -f "micro_ros_agent udp4" >/dev/null; then
        say "Agent 시작 (UDP 8888)"
        setsid ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 > /tmp/field_agent.log 2>&1 < /dev/null &
        started=$!
        echo "  로그: /tmp/field_agent.log. 보드는 접속에 실패하면 3초 뒤 스스로 재부팅해 다시 붙음"
    fi

    say "/scan, /odom 기다리는 중 (최대 40초)"
    local ok=""
    # topic list는 꺼진 Agent의 토픽도 한동안 보여 주므로 실제 메시지가 오는지로 판단
    local t0=$SECONDS
    while [ $((SECONDS - t0)) -lt 40 ]; do
        if timeout 3 ros2 topic echo --once /odom >/dev/null 2>&1 \
            && timeout 3 ros2 topic echo --once /scan >/dev/null 2>&1; then
            ok=1
            break
        fi
        sleep 1
    done
    if [ -z "$ok" ]; then
        echo "  !! 토픽이 안 보임. Agent 로그와 보드 Wi-Fi·Agent IP(field.sh monitor)를 확인"
    else
        say "주기 (각 6초)"
        timeout 6 ros2 topic hz /scan 2>/dev/null | grep -E 'average rate' | tail -1 | sed 's/^/  \/scan /' || true
        timeout 6 ros2 topic hz /odom 2>/dev/null | grep -E 'average rate' | tail -1 | sed 's/^/  \/odom /' || true
        timeout 4 ros2 topic echo --once /odom 2>/dev/null | sed -n '/position:/,/orientation:/p' | sed 's/^/  /' || true
    fi

    if [ -n "$started" ]; then
        kill -- "-$started" 2>/dev/null || kill "$started" 2>/dev/null || true
        echo "  이 명령이 띄운 Agent를 끔 (PID $started)"
    fi
}


cmd_calib() {
    [ $# -gt 0 ] || die "field.sh calib <명령>   예: field.sh calib status, field.sh calib deadband 40"
    ros_env
    # 답(/calib_reply)을 먼저 구독해 둔 뒤 명령을 보내고 3초까지 기다림
    python3 - "$*" <<'EOF'
import sys, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

rclpy.init()
node = Node('field_calib')
reply = {'data': None}
pub = node.create_publisher(String, 'calib', 10)
node.create_subscription(String, 'calib_reply', lambda m: reply.__setitem__('data', m.data), 10)

def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

start = time.time()
while pub.get_subscription_count() == 0 and time.time() - start < 5:
    spin(0.1)
if pub.get_subscription_count() == 0:
    sys.exit('/calib를 받는 보드가 없음. Agent(field.sh map/nav/check)가 떠 있고 보드가 붙어 있는지 확인')
spin(1.0)
pub.publish(String(data=sys.argv[1]))
start = time.time()
while reply['data'] is None and time.time() - start < 3:
    spin(0.05)
print(reply['data'] if reply['data'] is not None else '  답이 없음 (명령은 보냄)')
EOF
}


# 폰 앱(PhoneNav) 연결 여부. PHONE=0 field.sh nav 처럼 끌 수 있음
phone_flag() {
    if [ "${PHONE:-1}" = "1" ]; then
        echo "폰 앱(PhoneNav)에 넣을 노트북 IP: $(my_ip || echo ?)  (TCP 9100, 안 붙으면 sudo ufw allow 9100/tcp)" >&2
        echo true
    else
        echo false
    fi
}


# 런치의 Agent를 펌웨어 전송 방식에 맞춤
launch_transport() {
    if [ "$(transport_mode)" = serial ]; then
        local p
        p=$(port)
        port_free "$p"
        echo "transport:=serial device:=$p"
    else
        echo "transport:=udp"
    fi
}


cmd_map() {
    say "맵핑: RViz나 폰(탐색 모드)으로 로봇을 움직여 지도를 채운 뒤 다른 터미널에서 field.sh savemap"
    ros_env
    local phone
    phone=$(phone_flag)
    local targs
    targs=$(launch_transport)
    # shellcheck disable=SC2086
    ros2 launch final_project full_navigation.launch.py slam:=True phone:="$phone" $targs
}


cmd_savemap() {
    mkdir -p "$WS/map"
    local f
    for f in "$WS/map/final_map.yaml" "$WS/map/final_map.pgm"; do backup "$f"; done
    ros_env
    ros2 run nav2_map_server map_saver_cli -f "$WS/map/final_map"
    if [ -d "$SRC/colcon_ws/map" ]; then
        cp "$WS/map/final_map.yaml" "$WS/map/final_map.pgm" "$SRC/colcon_ws/map/"
        echo "저장소 사본에도 복사: $SRC/colcon_ws/map/final_map.{yaml,pgm}"
    fi
}


cmd_nav() {
    [ -f "$WS/map/final_map.yaml" ] || die "final_map이 없음. field.sh map 후 field.sh savemap"
    say "자율주행: RViz에서 2D Pose Estimate로 초기 위치를 준 뒤 RViz Nav2 Goal이나 폰 지도 탭으로 목표 지정"
    ros_env
    local phone
    phone=$(phone_flag)
    local targs
    targs=$(launch_transport)
    # shellcheck disable=SC2086
    ros2 launch final_project full_navigation.launch.py phone:="$phone" $targs
}


case "${1:-}" in
    sync) cmd_sync ;;
    setwifi) cmd_setwifi ;;
    setip) shift; cmd_setip "${1:-}" ;;
    transport) shift; cmd_transport "${1:-}" ;;
    calib) shift; cmd_calib "$@" ;;
    flash) cmd_flash ;;
    monitor) cmd_monitor ;;
    check) cmd_check ;;
    map) cmd_map ;;
    savemap) cmd_savemap ;;
    nav) cmd_nav ;;
    *) sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
