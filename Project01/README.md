# Project01 LiDAR 장애물 회피 주행
- 팀: 202035152 박민재, 202138150 홍사훈
- 작성자: 202035152 박민재

## 1. 수행 과정
> ESP32에 연결한 LiDAR의 스캔 데이터만으로 4륜 로봇이 벽과 장애물을 피해 주행하도록 구현했습니다. 차체를 직접 재서 정지 거리를 정하고, 전진·회전·후진 세 상태를 오가는 상태 머신으로 주행을 제어했습니다.

### 진행 내용
1. 모터 배선과 바퀴 회전 방향 확인
2. LiDAR 패킷 파싱, 각도별 거리 배열 구성
3. LiDAR 원시 각도를 로봇 정면 기준 각도로 변환, 차체에 가려지는 각도 제외
4. 차체 크기, LiDAR 장착 위치, 정지 후 밀림 거리 측정
5. LiDAR 거리 기준점과 차체 가림 각도 측정
6. 측정값으로 정지 거리 계산
7. 전방 통로·좌우·후방 거리 계산 함수 구현
8. 전진, 회전, 후진 상태 머신 구현
9. 주행 테스트로 정지 거리 여유 조정

## 2. 적용 이론·기술

### 2.1 LiDAR 패킷
- 시리얼로 연속해서 들어오는 고정 길이 패킷
- 패킷 구성: 시작 각도, 끝 각도, 여러 측정점의 거리와 신뢰도
- 헤더 두 바이트로 패킷 시작 탐색
- 측정점 각도는 시작 각도와 끝 각도 사이를 균등 분할해 계산
- 끝 각도가 시작 각도보다 작으면 한 바퀴를 넘어간 것으로 보고 보정

### 2.2 각도 좌표 변환
- LiDAR 원시 각도: 로봇 뒤쪽 0도 기준, 반시계 방향으로 증가
- 주행 판단 기준: 정면 0도, 왼쪽 양수, 오른쪽 음수인 상대 각도
- 상대 각도를 원시 각도 인덱스로 바꾸는 함수를 분리해, 판단 코드에서는 상대 각도만 사용

```cpp
int rawIndex(int rel) {
    return ((FRONT_DEG - rel) % 360 + 360) % 360;
}
```

### 2.3 정지 거리
- 정지 거리는 두 경우 중 더 먼 쪽으로 결정
  - 직진하다 멈출 때 차체 앞 끝이 장애물에 닿지 않는 거리
  - 멈춘 자리에서 제자리 회전할 때 차체 모서리가 장애물에 닿지 않는 거리
- 직진 기준: LiDAR에서 차체 앞 끝까지의 거리 + 정지 후 밀림 거리 + 여유
- 회전 기준: 차체 중심에서 모서리까지의 반지름에서 LiDAR가 차체 중심보다 앞선 만큼을 빼 LiDAR 기준으로 환산, 여기에 여유 추가
- 정지 거리보다 조금 더 먼 재출발 거리를 따로 두어 경계 근처의 정지·출발 반복 방지 (히스테리시스)

```cpp
const float STOP_BY_BRAKE = LIDAR_TO_FRONT_MM + BRAKE_DIST_MM + STOP_MARGIN_MM;
const float CENTER_OFFSET = (LIDAR_TO_REAR_MM - LIDAR_TO_FRONT_MM) / 2.0;
const float SWEEP_RADIUS  = sqrt(sq(ROBOT_LENGTH_MM / 2.0) + sq(ROBOT_WIDTH_MM / 2.0));
const float STOP_BY_TURN  = SWEEP_RADIUS - CENTER_OFFSET + STOP_MARGIN_MM;

const int STOP_DIST  = (int)max(STOP_BY_BRAKE, STOP_BY_TURN);
const int CLEAR_DIST = STOP_DIST + 100;
```

- 실제 차체 크기로는 회전 기준이 직진 기준보다 조금 더 멀어, 정지 거리는 회전 기준으로 결정

### 2.4 전방 통로 거리
- 정면 반원 안의 점을 로봇 기준 직교좌표로 변환
- 좌우 거리가 차폭 절반 + 옆 여유 안에 드는 점만 선택
- 선택한 점 중 가장 가까운 앞뒤 거리를 전방 거리로 사용
- 각도로만 정면을 자르면 멀리 있는 옆 벽까지 정면 장애물로 인식하는 문제를, 차가 실제로 지나갈 폭 안의 점만 보는 방식으로 해결

```cpp
float x = d * cos(rad);
float y = d * sin(rad);
if (fabs(y) <= CORRIDOR_HALF_MM && x < nearest) {
    nearest = x;
}
```

### 2.5 상태 머신
- FORWARD: 직진, 앞 대각선에 장애물이 가까우면 한쪽 바퀴를 감속해 반대쪽으로 회피
- TURN: 제자리 회전, 회전 방향은 좌우 중 평균 거리가 더 먼 쪽
- BACKUP: 좌우가 모두 막혔거나 회전이 오래 걸릴 때 짧은 후진
- 상태 전환 시 모터를 한 번 정지한 뒤 다음 동작 시작

## 3. 구현

### 3.1 파일 구성
- project01/project01.ino: ESP32 Arduino 스케치 (LiDAR 파싱, 거리 계산, 상태 머신, 모터 제어)
- images: 로봇 사진, LiDAR 근거리 측정 사진
- videos: 주행, 코너 탈출, 정지 밀림 측정 영상 원본 (README에는 GitHub 첨부 영상으로 삽입)

### 3.2 거리 배열 저장

```cpp
int degree = (int)(angle + 0.5);
if (degree >= 360) {
    degree = 0;
}
distances[degree] = distance;
```

- 각도를 반올림해 1도 단위 배열에 저장, 반올림 결과가 한 바퀴인 값은 0도로 처리
- 거리가 0인 측정 실패 값도 필터링 없이 그대로 저장
  - 필터링하면 그 각도에 예전 측정값이 남아, 이미 지나간 장애물을 계속 인식하는 문제 발생
  - 0은 거리 계산 시 유효값 검사에서 제외
- 유효값 검사에서 차체 가림 각도와 비정상적으로 큰 값도 함께 제외
- 각도가 한 바퀴를 넘어가는 시점으로 첫 스캔 완료 판단

### 3.3 구역별 거리
- 전방: 2.4의 통로 거리, 정지와 회전 종료 판단에 사용
- 앞 대각선 좌우: 구역 안 최솟값, 회피 조향 판단에 사용
- 좌우: 구역 안 평균값, 회전 방향 선택에 사용
- 후방: 구역 안 최솟값, 후진 중 정지에 사용
- 대각선은 가까운 점 하나에도 반응해야 하므로 최솟값, 회전 방향은 어느 쪽이 전체적으로 더 열려 있는지가 기준이므로 평균값 사용

### 3.4 상태 전이

- FORWARD에서 전방이 막히면 좌우를 확인해, 한쪽이라도 열려 있으면 TURN, 모두 막혀 있으면 BACKUP으로 전환
- TURN에서 전방이 재출발 거리보다 열리면 FORWARD로 복귀, 정해진 시간 안에 열리지 않으면 BACKUP으로 전환
- BACKUP에서 정해진 시간만큼 후진하거나 뒤가 막히면 TURN으로 전환

```cpp
case FORWARD:
    if (front < STOP_DIST) {
        if (left < STOP_DIST && right < STOP_DIST) {
            changeState(BACKUP);
        } else {
            turnDir = chooseTurnDir(left, right);
            changeState(TURN);
        }
    } else if (frontL < SIDE_DIST) {
        drive(FORWARD_SPEED, FORWARD_SPEED - VEER_DELTA);
    } else if (frontR < SIDE_DIST) {
        drive(FORWARD_SPEED - VEER_DELTA, FORWARD_SPEED);
    } else {
        drive(FORWARD_SPEED, FORWARD_SPEED);
    }
    break;
```

- TURN: 좌우 바퀴를 반대 방향으로 돌려 제자리 회전
- BACKUP: 후진 중 뒤가 막히면 즉시 정지 후 TURN으로 전환

### 3.5 안전 정지
- 첫 스캔 완료 전이나 LiDAR 패킷이 일정 시간 끊기면 모터 정지, FORWARD 상태로 복귀
- 제어 판단과 시리얼 출력을 각각 일정 주기로 실행해 패킷 읽기 지연 방지

## 4. 구현 결과

<p align="center"><img src="images/project01_thumbnail.jpg" width="50%"></p>

### 4.1 측정
- 차체 크기와 LiDAR 위치를 줄자로 측정해 코드 상수에 반영
- 정지 명령 후 밀림 거리는 슬로모션 촬영으로 확인

https://github.com/user-attachments/assets/aefefe6b-ebbf-41d5-9f9c-170428e374a6

**LiDAR 거리 기준점**
- LiDAR 겉면에서 손까지 거리를 바꿔 가며 출력값과 비교
- 출력이 실제 거리보다 항상 일정하게 큼 → LiDAR의 거리 기준은 겉면이 아닌 회전 중심
  - 정지 거리 계산도 LiDAR 중심 기준으로 설정
- 아주 가까운 거리에서도 0 없이 정상 측정 → 주행 중 들어오는 0은 장애물이 아닌 측정 실패로 처리

<p align="center">
  <img src="images/project01_50mm.jpg" width="32%">
  <img src="images/project01_100mm.jpg" width="32%">
  <img src="images/project01_150mm.jpg" width="32%">
</p>

**차체 가림 각도**
- 주변이 빈 곳에서 로봇 방향을 바꿔 두 번 스캔, 두 번 모두 0이 나온 각도를 차체 가림 각도로 판단
- 그 범위 양쪽에 여유를 두어 마스크로 설정
- 차체와 관계없는 각도에서도 비정상적으로 큰 이상치 발생 → 각도별 처리 대신 상한값 하나로 일괄 제외

### 4.2 정지 여유 조정
- 초기 여유값: 장애물에 예상보다 가까이 접근한 뒤 정지
- 여유값 증가 후: 장애물 앞에서 충분한 거리를 두고 정지 후 회전

### 4.3 주행
**장애물 회피**
- 의자 다리와 원형 스툴 사이에서 충돌 없이 방향 전환

https://github.com/user-attachments/assets/22642cdf-7ba9-4383-8c4a-bc9198b1d56a

**회피 주행**
- 벽 모서리의 소화기 앞에서 정지, 회전 후 벽을 따라 탈출

https://github.com/user-attachments/assets/c7ac08cd-5385-4086-874c-f30523bdc11e

**코너 탈출**
- 벽 모서리 진입 후 한쪽 방향 회전으로 탈출

https://github.com/user-attachments/assets/3a7a256a-4afa-4eb9-be1f-1e706aeafa04

**분석**
- 코너에서 좌우 번갈아 회전하는 진동 없이 한 방향 회전으로 탈출
  - 원인: 회전 방향을 TURN 진입 시 한 번만 결정하고, 전방이 재출발 거리보다 열릴 때까지 같은 방향 유지
  - 매 주기 좌우를 다시 비교하는 방식이었다면, 좌우가 비슷하게 막힌 코너에서 방향이 계속 바뀌었을 가능성
- 의자 다리처럼 가는 장애물도 통로 폭 안에 점 하나만 들어오면 전방 거리 감소로 정지

## 5. 실행 방법
1. Arduino IDE에서 project01/project01.ino 열기
2. LiDAR 커넥터를 뺀 상태로 ESP32에 업로드, 업로드 후 LiDAR 연결과 모터 배터리 전원 켜기 (7. 참고 사항)
3. 처음 조립했거나 배선을 바꿨으면 MOTOR_CHECK를 1로 바꿔 업로드 후 바퀴 방향 확인
   - 반대로 도는 바퀴는 해당 바퀴의 REVERSED 상수를 true로 변경
4. MOTOR_CHECK를 0으로 되돌려 업로드, LiDAR 스캔 수신 후 주행 시작
5. 시리얼 모니터에서 현재 상태와 구역별 거리를 확인

```
상태(회전 방향) | F:전방 FL:앞왼쪽 FR:앞오른쪽 | L:왼쪽 R:오른쪽 B:후방
```

- 해당 구역에 유효한 점이 없으면 9999로 표시
- 스캔 전에는 Waiting for LiDAR..., 패킷이 끊기면 LiDAR timeout -> stop 출력

## 6. 필수 의존성
- Arduino IDE, ESP32 보드 패키지
- 추가 라이브러리 없음
- 모터 드라이버와 LiDAR 핀 연결은 261121 실습과 동일, 스케치 맨 위 define에 정리

## 7. 참고 사항
- LiDAR를 꽂은 채 업로드 시 플래시 칩 연결 확인 실패, RAM 쓰기 실패 등의 오류로 업로드 실패
  - 업로드 속도나 배터리 상태를 바꿔도 실패, LiDAR 커넥터를 뺀 뒤에야 성공
  - 원인 추정: LiDAR 모터의 전류 소모로 업로드 중 USB 전원 전압 강하
- 패킷의 신뢰도와 CRC는 미검사, 헤더와 각도 범위만으로 잘못된 패킷 제외
- 첫 스캔 완료 표시는 한 번 켜지면 유지되므로, 주행 중 LiDAR 끊김은 타임아웃으로만 정지
- 차체 가림 각도는 LiDAR 장착 상태에 따라 달라지므로, LiDAR 재장착 시 재측정 필요
