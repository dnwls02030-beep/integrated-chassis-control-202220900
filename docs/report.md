# Integrated Chassis Control Project Report

**Student ID**: 202220900
**Name**: 송우진
**Course**: Automatic Control
**Project**: Integrated Chassis Control
**Date**: 2026-06-23

---

# 1. Design Overview

본 프로젝트의 목적은 14DOF 차량 모델에 대해 통합 샤시 제어기를 설계하고, controller OFF baseline 대비 주요 KPI를 개선하는 것이다. 평가 시나리오는 A1 Double Lane Change, A3 Step Steer, A4 Steady-State Circular, A7 Brake-in-Turn, B1 Straight Braking, D1 DLC + Braking으로 구성된다.

본 설계에서는 복잡한 optimal control보다 구현 안정성과 튜닝 가능성을 우선하여 다음과 같은 구조를 사용하였다.

* Lateral control: PID 기반 AFS + slip angle 기반 ESC
* Longitudinal control: wheel slip 기반 ABS brake relief
* Vertical control: skyhook 기반 CDC damping control
* Coordinator: steering, brake torque, damping coefficient allocation

최종 controller는 모든 시나리오에서 안정적으로 동작하도록 설계하였다. 특히 A7 Brake-in-Turn, A4 Steady-State Circular, B1 ABS slip reduction에서 의미 있는 성능 개선을 얻었다. 반면 path error를 직접 입력으로 받지 못하는 구조적 한계 때문에 A1/D1 lateral deviation 개선에는 한계가 있었다.

---

# 2. Mathematical Modeling

## 2.1 Bicycle Model for Lateral Dynamics

실제 검증 plant는 14DOF 차량 모델이지만, controller 설계의 기본 방향은 bicycle model을 이용하여 설정하였다. Bicycle model은 차량의 횡방향 동역학을 단순화한 모델로, 차량의 lateral velocity와 yaw rate를 주요 상태로 사용한다.

상태 변수는 다음과 같이 정의하였다.

```text
x = [vy; r]

vy : lateral velocity
r  : yaw rate
```

입력은 전륜 조향각으로 두었다.

```text
u = delta
```

선형 타이어 모델과 작은 slip angle을 가정하면 횡방향 동역학은 다음과 같이 나타낼 수 있다.

```text
vy_dot =
-(Cf + Cr)/(m*Vx) * vy
+ ((lr*Cr - lf*Cf)/(m*Vx) - Vx) * r
+ Cf/m * delta
```

```text
r_dot =
(lr*Cr - lf*Cf)/(Iz*Vx) * vy
- (lf^2*Cf + lr^2*Cr)/(Iz*Vx) * r
+ lf*Cf/Iz * delta
```

이를 상태공간 형태로 쓰면 다음과 같다.

```text
x_dot = A*x + B*u
```

```text
A =
[ -(Cf+Cr)/(m*Vx),        (lr*Cr-lf*Cf)/(m*Vx) - Vx
  (lr*Cr-lf*Cf)/(Iz*Vx), -(lf^2*Cf+lr^2*Cr)/(Iz*Vx) ]
```

```text
B =
[ Cf/m
  lf*Cf/Iz ]
```

본 프로젝트에서는 AFS가 yaw rate 추종을 목표로 하므로 출력은 yaw rate로 두었다.

```text
y = r
```

또한 slip angle은 다음과 같이 근사할 수 있다.

```text
beta = atan(vy/Vx) ≈ vy/Vx
```

이 단순 모델은 작은 slip angle 영역에서는 유용하지만, A7이나 D1처럼 제동과 조향이 동시에 발생하는 상황에서는 tire saturation과 load transfer 때문에 오차가 커질 수 있다. 따라서 최종 gain은 bicycle model 기반의 직관을 바탕으로 정하고, 14DOF simulation 결과를 반복 확인하면서 보정하였다.

---

# 3. Controller Design

## 3.1 Lateral Controller: AFS + ESC

횡방향 제어기는 크게 두 가지 역할을 수행한다.

첫 번째는 yaw rate tracking을 위한 AFS 보조 조향이고, 두 번째는 slip angle이 커질 때 차량 자세를 안정화하기 위한 ESC yaw moment 생성이다.

Yaw rate error는 다음과 같이 정의하였다.

```text
e_r = r_ref - r
```

AFS 보조 조향각은 PID 형태로 계산하였다.

```text
delta_AFS =
Kp * e_r
+ Ki * integral(e_r)
+ Kd * derivative(e_r)
```

최종 코드에서는 기본 CTRL.LAT gain을 그대로 사용하지 않고, simulation을 통해 다음 보정 계수를 적용하였다.

```matlab
Kp_eff = 1.20 * CTRL.LAT.Kp;
Ki_eff = 1.00 * CTRL.LAT.Ki;
Kd_eff = 1.40 * CTRL.LAT.Kd;
```

Kp를 증가시키면 yaw rate error에 더 빠르게 반응할 수 있다. 하지만 Kp만 증가시키면 overshoot와 tire utilization이 커질 수 있으므로 Kd도 함께 증가시켜 응답을 감쇠시키도록 하였다. Ki는 정상상태 오차를 줄이는 역할을 하지만, 과도하게 키울 경우 integral windup이 발생할 수 있으므로 기존 값을 유지하였다.

AFS 보조 조향각은 다음과 같이 제한하였다.

```text
|delta_AFS| <= 3 deg
```

초기 실험에서는 2 deg, 2.7 deg, 3 deg, 4 deg 제한을 비교하였다. 2 deg에서는 A1 sideSlipMax가 목표 3 deg를 넘는 경우가 있었고, 4 deg는 A3 결과를 거의 바꾸지 못했다. 따라서 최종적으로 3 deg를 사용하였다.

속도에 따른 gain scheduling도 적용하였다.

```text
speedScale = min(1.2, max(0.4, 20/Vx))
```

고속에서는 작은 조향 입력도 차량 거동에 큰 영향을 주므로 보조 조향을 줄이고, 저속에서는 조향 효과를 확보하도록 하였다.

---

## 3.2 ESC Yaw Moment Control

ESC는 slip angle이 일정 기준을 넘을 때만 개입하도록 설계하였다.

```text
beta_threshold = 3 deg
```

Slip angle이 threshold보다 커지면 다음과 같이 yaw moment를 생성하였다.

```text
Mz = -K_beta * sign(beta) * (abs(beta) - beta_threshold)
```

최종 parameter는 다음과 같다.

```matlab
beta_th = deg2rad(3);
K_beta = 60000;
MzMax  = 9000;
```

음의 부호는 slip angle이 증가하는 방향과 반대 방향으로 yaw moment를 걸기 위한 것이다. 즉, 차량의 yaw instability가 커질 때 이를 억제하는 방향으로 제어 입력을 생성한다.

ESC yaw moment는 coordinator에서 좌우 brake torque 차이로 변환된다. 전후 분배는 단순하게 front 60%, rear 40%로 두었다.

```text
Mz_front = 0.6 * Mz
Mz_rear  = 0.4 * Mz
```

각 axle에서 필요한 좌우 brake torque 차이는 다음과 같이 계산하였다.

```text
dT_front = Mz_front * Rw / track_f
dT_rear  = Mz_rear  * Rw / track_r
```

그리고 좌우 wheel에 반대 부호로 적용하여 yaw moment를 만들었다.

```text
FL = FL + dT_front
FR = FR - dT_front
RL = RL + dT_rear
RR = RR - dT_rear
```

이 방식은 복잡한 WLS allocation보다 단순하지만, A7 Brake-in-Turn에서 차량 자세 안정화에 효과적이었다.

---

## 3.3 Longitudinal Controller: ABS Brake Relief

종방향 제어는 wheel slip을 줄이는 ABS 기능을 중심으로 설계하였다. B1 straight braking 시나리오에서는 이미 open-loop brake command가 들어가므로, 제어기가 추가 제동력을 크게 넣으면 wheel lock이나 instability가 발생할 수 있다.

따라서 최종 설계에서는 추가 제동력을 넣지 않았다.

```text
Fx_total = 0
```

대신 wheel slip이 커질 때 brake torque를 줄이는 brake relief 방식을 사용하였다.

목표 slip 기준은 다음과 같이 두었다.

```text
kappa_target = 0.12
```

4개 wheel 중 최대 slip을 사용하였다.

```text
slipAbsMax = max(abs(wheelSlip))
```

Relief rule은 다음과 같다.

```matlab
if slipAbsMax > 0.50
    relief = 0.90;
elseif slipAbsMax > 0.35
    relief = 0.75;
elseif slipAbsMax > 0.25
    relief = 0.60;
elseif slipAbsMax > 0.18
    relief = 0.40;
elseif slipAbsMax > 0.12
    relief = 0.25;
else
    relief = 0.00;
end
```

Relief 값은 brake torque를 줄이는 정도를 의미한다. 예를 들어 relief가 0.40이면 brake torque를 줄이는 방향의 명령을 coordinator에 전달한다.

급격한 brake relief 변화는 jerk를 증가시킬 수 있으므로 rate limit을 적용하였다.

```text
reliefRate = 8.0 [1/s]
```

연속적인 proportional relief 방식도 시험하였다.

```text
relief = 2.8 * (slipAbsMax - kappa_target)
```

하지만 실제 B1 simulation에서 stoppingDistance와 absSlipRMS가 모두 소폭 악화되었으므로 최종적으로는 계단식 rule-based ABS를 선택하였다.

---

## 3.4 Vertical Controller: Skyhook CDC

Vertical controller는 skyhook 원리를 이용하여 damping coefficient를 결정하였다. 기본 아이디어는 sprung mass velocity와 suspension relative velocity의 부호를 비교하여, 차체 진동을 줄이는 방향일 때 큰 damping을 적용하는 것이다.

Suspension relative velocity는 다음과 같이 정의하였다.

```text
zrel_dot = zs_dot - zu_dot
```

Skyhook condition은 다음과 같다.

```text
if zs_dot * zrel_dot > 0
    damping = high
else
    damping = low
end
```

추가적으로 좌우 suspension deflection 차이를 roll proxy로, 전후 deflection 차이를 pitch proxy로 사용하여 roll/pitch가 커질 때 damping을 증가시키는 구조도 시험하였다.

다만 본 project의 P1 scoring 환경에서는 vertical controller 수정 전후 A1/D1의 KPI가 거의 변하지 않았다. 이는 현재 generic bicycle fallback 환경에서 CDC가 주요 KPI에 강하게 반영되지 않았기 때문으로 판단된다. 따라서 vertical controller는 통합 제어 구조를 완성하는 역할로 사용하였고, 최종 점수 향상은 lateral 및 longitudinal controller가 주로 담당하였다.

---

# 4. Simulation Results

최종 controller에 대해 grade.m을 실행한 결과는 다음과 같다.

```text
Quantitative score = 47.33 / 70.00
```

Student information을 입력하지 않았을 때는 -5점 deduction이 발생했지만, student_info.m에 학번과 이름을 입력하면 해당 감점은 제거될 수 있다.

최종 scoring 결과는 다음과 같다.

```text
A3 yawRateOvershoot       = 2.8971    score 0.00 / 4
A3 yawRateRiseTime        = 0.1320    score 4.00 / 4
A3 yawRateSettling        = 1.2230    score 1.89 / 4

A1 sideSlipMax            = 2.9214    score 6.00 / 6
A1 LTR_max                = 0.8185    score 3.18 / 5
A1 lateralDevMax          = 1.8694    score 0.00 / 4

A4 understeerGradient     = 0.0007    score 5.00 / 5
A4 sideSlipMax            = 1.1713    score 5.00 / 5

A7 sideSlipMax            = 1.9022    score 8.00 / 8
A7 LTR_max                = 0.3274    score 7.00 / 7

B1 stoppingDistance       = 69.1847   score 0.00 / 5
B1 absSlipRMS             = 0.1902    score 1.99 / 5

D1 sideSlipMax            = 3.8892    score 4.00 / 4
D1 LTR_max                = 0.8185    score 1.27 / 2
D1 lateralDevMax          = 1.8694    score 0.00 / 2
```

---

## 4.1 A3 Step Steer

A3는 ISO 7401 Step Steer 시나리오로, yaw rate tracking 성능을 확인하는 시나리오이다.

Controller OFF 결과는 다음과 같았다.

```text
sideSlipMax        = 1.1138
LTR_max            = 0.4157
yawRateOvershoot   = 2.6997
yawRateRiseTime    = 0.2470
yawRateSettling    = 1.4620
tireUtilizationMax = 0.6531
```

Controller ON 결과는 다음과 같았다.

```text
sideSlipMax        = 0.9193
LTR_max            = 0.3661
yawRateOvershoot   = 2.8971
yawRateRiseTime    = 0.1320
yawRateSettling    = 1.2230
tireUtilizationMax = 0.7289
```

AFS 제어를 적용한 결과 rise time은 0.2470 s에서 0.1320 s로 크게 감소하였다. Settling time도 1.4620 s에서 1.2230 s로 개선되었다. 또한 sideSlipMax와 LTR_max도 감소하여 차량 자세 안정성은 향상되었다.

다만 yawRateOvershoot는 2.6997에서 2.8971로 증가하였다. 이는 yaw rate tracking을 빠르게 만들기 위해 Kp를 증가시킨 결과, 초기 과도응답이 다소 커졌기 때문으로 판단된다. 즉, A3에서는 rise time 및 settling time 개선과 overshoot 억제 사이의 trade-off가 존재하였다.

![A3 yaw rate response](figures/A3_yaw_rate_response.png)

Figure 1. A3 Step Steer yaw rate response. The controller reduces rise time and settling time compared with the baseline response trend.

---

## 4.2 A1 Double Lane Change

A1은 ISO 3888-1 Double Lane Change 시나리오이다. 이 시나리오에서는 path following 중 큰 lateral acceleration과 roll load transfer가 발생하므로 side slip과 LTR 제어가 중요하다.

Controller OFF 결과는 다음과 같았다.

```text
sideSlipMax   = 3.0154
LTR_max       = 0.8635
lateralDevMax = 1.8270
```

Controller ON 결과는 다음과 같았다.

```text
sideSlipMax   = 2.9214
LTR_max       = 0.8185
lateralDevMax = 1.8694
```

AFS와 ESC를 적용한 결과 sideSlipMax는 3.0154 deg에서 2.9214 deg로 감소하였고, target 3 deg를 만족하였다. LTR_max도 0.8635에서 0.8185로 감소하였다. 따라서 차량 안정성 측면에서는 개선이 있었다.

하지만 lateralDevMax는 1.8270 m에서 1.8694 m로 오히려 증가하였다. 이는 본 controller가 lateral path error를 직접 입력으로 사용하지 않고 yaw rate error만 이용하기 때문이다. 즉, AFS는 차량의 yaw motion을 안정화하지만, reference path와 차량 위치 사이의 deviation을 직접 줄이는 구조는 아니다.

---

## 4.3 A4 Steady-State Circular

A4는 정상상태 원선회 시나리오로, understeer gradient와 side slip 특성을 평가한다.

최종 결과는 다음과 같다.

```text
understeerGradient = 0.0007
sideSlipMax        = 1.1713
```

두 KPI 모두 목표를 만족하여 A4는 10점 만점을 얻었다.

튜닝 과정에서 small yaw-rate error deadband를 넣은 적이 있었는데, 이 경우 A1/D1의 LTR은 약간 개선되었으나 A4 sideSlipMax가 controller OFF 대비 개선되지 않아 A4 점수가 0점으로 떨어졌다. 따라서 최종 controller에서는 deadband를 제거하였다.

이 결과는 정상상태 선회에서는 작은 yaw rate error도 계속 보정하는 것이 유리하다는 것을 보여준다.

---

## 4.4 A7 Brake-in-Turn

A7은 선회 중 제동이 들어가는 Brake-in-Turn 시나리오이다. 이 시나리오는 tire utilization이 커지고 차량이 쉽게 yaw instability에 빠질 수 있으므로 ESC와 ABS의 통합 효과가 중요하다.

Controller OFF에서는 다음과 같이 차량 불안정성이 매우 컸다.

```text
sideSlipMax        = 30.4776
LTR_max            = 0.6808
tireUtilizationMax = 1.0467
```

Controller ON에서는 다음과 같이 크게 개선되었다.

```text
sideSlipMax        = 1.9022
LTR_max            = 0.3274
tireUtilizationMax = about 0.87~0.88
```

SideSlipMax가 30 deg 이상에서 약 1.90 deg로 감소한 것은 가장 큰 성능 향상이다. 이는 AFS가 yaw rate error를 줄이고, slip angle이 커질 때 ESC yaw moment가 차량 회전을 안정화했기 때문이다.

또한 LTR_max도 0.6808에서 0.3274로 감소하였다. 이는 brake-in-turn 상황에서 차량의 roll load transfer가 완화되었음을 의미한다.
![A7 side slip angle](figures/A7_side_slip.png)

Figure 2. A7 Brake-in-Turn side slip angle response. The slip angle remains bounded under the controller.

![A7 load transfer ratio](figures/A7_LTR.png)

Figure 3. A7 Brake-in-Turn load transfer ratio response. The LTR remains below the rollover-critical region.
---

## 4.5 B1 Straight Braking

B1은 100 km/h에서 정지하는 straight braking 시나리오이다. 본 설계의 ABS는 stopping distance를 직접 최소화하기보다는 wheel slip을 줄이는 방향으로 설계하였다.

Controller OFF 결과는 다음과 같았다.

```text
stoppingDistance = 72.2992
absSlipRMS       = 0.7295
```

Controller ON 결과는 다음과 같았다.

```text
stoppingDistance = 69.1847
absSlipRMS       = 0.1902
```

Stopping distance는 72.2992 m에서 69.1847 m로 감소하였지만, target 40 m에는 도달하지 못했다. 반면 absSlipRMS는 0.7295에서 0.1902로 크게 감소하였다. 즉, 제동거리 측면에서는 한계가 있었지만 wheel lock에 가까운 과도한 slip은 성공적으로 줄였다.

추가 제동력을 넣는 방식도 시험했으나, wheel slip이 커지고 안정성이 나빠져 최종 설계에서는 제거하였다. 따라서 최종 controller는 ABS brake relief 중심 구조를 유지하였다.
![B1 vehicle speed](figures/B1_vehicle_speed.png)

Figure 4. B1 Straight Braking vehicle speed response.

![B1 wheel slip ratio](figures/B1_wheel_slip.png)

Figure 5. B1 wheel slip ratio response. The ABS relief controller reduces excessive wheel slip during braking.
---

## 4.6 D1 DLC + Braking

D1은 Double Lane Change와 제동이 결합된 통합 시나리오이다. 횡방향 안정성과 제동 안정성이 동시에 요구된다.

Controller OFF 결과는 다음과 같았다.

```text
sideSlipMax   = 4.9057
LTR_max       = 0.8635
lateralDevMax = 1.8270
```

Controller ON 결과는 다음과 같았다.

```text
sideSlipMax   = 3.8892
LTR_max       = 0.8185
lateralDevMax = 1.8694
```

SideSlipMax는 4.9057 deg에서 3.8892 deg로 감소하여 target 4 deg를 만족하였다. LTR_max도 0.8635에서 0.8185로 감소하였다. 따라서 D1에서도 차량 안정성 측면에서는 개선이 있었다.

하지만 lateralDevMax는 A1과 마찬가지로 증가하였다. 이는 path error를 직접 사용하는 제어기가 아니기 때문에 발생한 한계이다.

---

# 5. Discussion and Limitations

## 5.1 Successful Points

첫 번째로, A7 Brake-in-Turn에서 가장 큰 성능 향상을 얻었다. Controller OFF에서는 sideSlipMax가 30 deg 이상으로 증가했지만, controller ON에서는 약 1.90 deg로 감소하였다. 이는 slip angle 기반 ESC와 AFS yaw rate tracking이 효과적으로 작동했기 때문이다.

두 번째로, A4 Steady-State Circular에서 understeerGradient와 sideSlipMax 모두 target을 만족하였다. 이는 controller가 정상상태 선회 특성을 크게 해치지 않으면서 안정성을 유지했음을 의미한다.

세 번째로, B1 braking에서 absSlipRMS를 크게 줄였다. Controller OFF의 absSlipRMS는 0.7295였으나, controller ON에서는 0.1902로 감소하였다. 이는 ABS brake relief가 wheel lock을 억제하는 데 효과가 있었음을 보여준다.

---

## 5.2 Limitations

가장 큰 한계는 A1과 D1의 lateralDevMax이다. 본 제어기는 yawRateRef, yawRate, slipAngle, vx를 이용하지만, lateral path error나 heading error를 직접 입력으로 받지 않는다. 따라서 path deviation을 직접 줄이기 어렵다.

두 번째 한계는 B1 stoppingDistance이다. Target은 40 m였지만 최종 결과는 69.1847 m였다. 추가 제동력을 넣으면 stopping distance를 줄일 가능성은 있지만, wheel slip과 안정성이 악화될 수 있어 최종 설계에서는 사용하지 않았다.

세 번째 한계는 A3 yawRateOvershoot이다. Kp와 Kd gain을 조정하여 rise time과 settling time은 개선하였지만, overshoot는 controller OFF보다 개선되지 못했다. 이는 빠른 응답과 overshoot 억제 사이의 trade-off 때문이다.

---

## 5.3 Tuning Process

튜닝 과정에서 여러 controller parameter를 비교하였다.

AFS steering limit은 2 deg, 2.7 deg, 3 deg, 4 deg를 시험하였다. 2 deg는 A1 sideSlipMax가 target 3 deg를 넘었고, 4 deg는 A3 결과를 거의 변화시키지 못했다. 3 deg가 전체 시나리오에서 가장 안정적인 결과를 보였다.

Small yaw-rate error deadband도 시험하였다. Deadband를 넣으면 A1/D1의 LTR은 약간 개선되었지만 A4 sideSlipMax 점수가 5점에서 0점으로 떨어졌다. 따라서 최종 설계에서는 deadband를 제거하였다.

ABS는 계단식 relief와 연속식 proportional relief를 비교하였다. 연속식 relief는 이론적으로 더 부드럽지만, 실제 B1 결과에서는 stoppingDistance와 absSlipRMS가 모두 소폭 악화되었다. 따라서 최종 설계에서는 계단식 rule-based ABS를 유지하였다.

Vertical controller는 skyhook 및 roll/pitch boost를 시험하였다. 하지만 P1 scoring 시나리오에서는 KPI 변화가 거의 없어서 주요 성능 향상 요소로 작용하지는 않았다.

---

# 6. Future Improvements

추가적인 개선 방향은 다음과 같다.

## 6.1 Path Error Based AFS

A1과 D1의 lateral deviation을 줄이기 위해서는 yaw rate error뿐 아니라 lateral path error와 heading error를 제어 입력으로 사용하는 것이 필요하다. 예를 들어 Stanley controller나 preview controller의 path error 정보를 AFS controller에 전달할 수 있다면 lateralDevMax를 줄일 수 있을 것이다.

## 6.2 Slip Ratio Tracking ABS

현재 ABS는 rule-based relief 구조이다. 향후에는 다음과 같이 slip error를 직접 제어하는 PI controller를 적용할 수 있다.

```text
e_kappa = kappa_target - kappa
```

```text
brake_relief = Kp_abs * e_kappa + Ki_abs * integral(e_kappa)
```

이를 통해 absSlipRMS를 더 줄이고, stopping distance와 slip control 사이의 trade-off를 더 정밀하게 조절할 수 있을 것이다.

## 6.3 WLS Based Brake Allocation

현재 ESC yaw moment는 단순한 전후 60:40 분배와 좌우 brake torque 차이로 구현하였다. 향후에는 각 wheel의 vertical load, tire utilization, friction circle constraint를 고려한 Weighted Least Squares allocation을 사용할 수 있다. 이를 통해 A7/D1과 같은 combined braking/cornering 상황에서 더 안정적인 actuator allocation이 가능할 것이다.

## 6.4 More Effective Vertical Control Evaluation

본 프로젝트의 P1 scoring에서는 vertical controller의 영향이 제한적이었다. 향후에는 bump road, sine sweep, ride comfort 시나리오를 추가하여 CDC controller의 효과를 별도로 평가할 필요가 있다.

---

# 7. Conclusion

본 프로젝트에서는 14DOF 차량 모델에 대해 AFS, ESC, ABS, CDC를 포함한 통합 샤시 제어기를 구현하였다. 최종 controller는 PID 기반 AFS, slip angle 기반 ESC, rule-based ABS, skyhook CDC, simple actuator coordinator로 구성된다.

최종 정량 점수는 47.33 / 70.00이었다. A7 Brake-in-Turn과 A4 Steady-State Circular에서는 만점에 가까운 성능을 얻었고, B1에서는 absSlipRMS를 크게 줄였다. A1과 D1에서는 sideSlipMax와 LTR_max를 개선하였지만, lateralDevMax는 개선하지 못했다.

이 결과로부터 yaw rate와 slip angle 기반 제어는 차량 안정성 개선에는 효과적이지만, path deviation을 줄이기 위해서는 path error 기반 제어 입력이 추가로 필요하다는 결론을 얻었다. 또한 ABS는 wheel slip 억제에는 효과적이었지만, stopping distance를 크게 줄이기 위해서는 더 정밀한 slip ratio tracking 및 brake force allocation이 필요하다.

---

# References

[1] ISO 3888-1:2018, Passenger cars — Test track for a severe lane-change manoeuvre.
[2] ISO 7401:2011, Road vehicles — Lateral transient response test methods — Open-loop test methods.
[3] ISO 4138:2021, Passenger cars — Steady-state circular driving behaviour — Open-loop test methods.
[4] ISO 21994:2007, Passenger cars — Stopping distance at straight-line braking with ABS.
[5] Rajamani, R., Vehicle Dynamics and Control, 2nd ed., Springer, 2012.
[6] Wong, J. Y., Theory of Ground Vehicles, 4th ed., Wiley, 2008.

---

# Appendix A. AI Tool Usage

본 프로젝트 수행 과정에서 ChatGPT를 사용하였다. 사용 범위는 다음과 같다.

* MATLAB 오류 메시지 해석
* controller 구조 설계 방향 검토
* PID gain tuning 방향 제안
* ABS rule-based relief와 proportional relief 비교
* grade.m 결과 해석

최종 controller 구조와 gain 선택은 run_icc_scenario 및 grade.m을 반복 실행하여 직접 검증한 결과를 기준으로 결정하였다.
