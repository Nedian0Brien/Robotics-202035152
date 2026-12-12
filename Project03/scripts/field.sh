#!/usr/bin/env bash
# 실습 노트북에서 실물 PCB 로봇 주행을 준비하고 실행하는 명령 모음
#
#   field.sh sync      저장소를 받아 final_project 패키지·지도·BT·RViz 설정을 작업 공간에 두고 빌드
#   field.sh setip     펌웨어 sdkconfig의 Agent IP를 이 노트북 IP로 바꿈 (IP를 주면 그 값)
#   field.sh flash     펌웨어 main/ 파일을 덮어쓰고 빌드·플래시 (Wi-Fi 설정이 든 sdkconfig는 유지)
#   field.sh monitor   USB 시리얼 모니터. 보정 명령(show, sign, motor, front, yaw, deadband, kp, ki, zero, save)
#   field.sh check     Agent를 띄워 /scan, /odom이 들어오는지와 주기를 확인
#   field.sh map       맵핑 실행 (slam_toolbox)
#   field.sh savemap   맵핑 중인 지도를 final_map으로 저장하고 저장소 사본에도 복사
#   field.sh nav       저장한 final_map으로 자율주행 실행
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

agent_ip() { grep -E '^CONFIG_MICRO_ROS_AGENT_IP=' "$FW/sdkconfig" | cut -d'"' -f2 || true; }
my_ip() { hostname -I 2>/dev/null | awk '{print $1}'; }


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

    local aip mip
    aip=$(agent_ip)
    mip=$(my_ip || true)
    echo "  sdkconfig Agent IP: $aip / 이 노트북 IP: ${mip:-?}"
    if [ -n "$mip" ] && [ "$aip" != "$mip" ]; then
        echo "  !! 두 IP가 다름. 같은 Wi-Fi라면 field.sh setip 후 다시 flash"
    fi

    say "빌드·플래시"
    local p
    p=$(port)
    idf "idf.py build && idf.py -p '$p' flash"
    echo "완료. 보정은 field.sh monitor, 연결 확인은 field.sh check"
}


cmd_monitor() {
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
    if ! pgrep -f "micro_ros_agent udp4" >/dev/null; then
        say "Agent 시작 (UDP 8888)"
        setsid ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 > /tmp/field_agent.log 2>&1 < /dev/null &
        started=$!
        echo "  로그: /tmp/field_agent.log. 보드가 이미 켜져 있었다면 리셋 버튼을 누름"
    fi

    say "/scan, /odom 기다리는 중 (최대 40초)"
    local ok=""
    for _ in $(seq 1 20); do
        local topics
        topics=$(ros2 topic list 2>/dev/null || true)
        if grep -q '^/odom$' <<<"$topics" && grep -q '^/scan$' <<<"$topics"; then
            ok=1
            break
        fi
        sleep 2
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


cmd_map() {
    say "맵핑: RViz에서 로봇을 움직여 지도를 채운 뒤 다른 터미널에서 field.sh savemap"
    ros_env
    ros2 launch final_project full_navigation.launch.py slam:=True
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
    say "자율주행: RViz에서 2D Pose Estimate로 초기 위치를 준 뒤 Nav2 Goal"
    ros_env
    ros2 launch final_project full_navigation.launch.py
}


case "${1:-}" in
    sync) cmd_sync ;;
    setip) shift; cmd_setip "${1:-}" ;;
    flash) cmd_flash ;;
    monitor) cmd_monitor ;;
    check) cmd_check ;;
    map) cmd_map ;;
    savemap) cmd_savemap ;;
    nav) cmd_nav ;;
    *) sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
