"""모터 상수로 차의 최고 속도와 최대 가속도를 구한다. (담당: 하드웨어·컨트롤, ECAD 3주차 식)

단위는 전부 SI 다. kE [V·s/rad], kT [N·m/A], 전압 [V], 전류 [A], 길이 [m], 질량 [kg].
기어비는 모터 회전수 ÷ 바퀴 회전수 (감속이면 1보다 크다).
"""


def v_max(v_bat, k_e, gear_ratio, wheel_radius):
    """무부하 최고 속도 (m/s). (담당: 하드웨어·컨트롤)

    v_max = (V_BAT / kE) / 기어비 × r_wheel

    V_BAT / kE 는 역기전력이 배터리 전압과 같아지는 모터 각속도(rad/s)다.
    kE 가 큰 모터(낮은 kV)일수록 최고 속도가 낮다.
    """
    raise NotImplementedError('v_max: 하드웨어·컨트롤 담당 구현 필요')


def a_max(k_t, i_max, gear_ratio, mass, wheel_radius):
    """최대 가속도 (m/s²). (담당: 하드웨어·컨트롤)

    a_max = kT × I_max × 기어비 / (m × r_wheel)

    kT × I_max 는 모터 최대 토크(N·m)다. 기어비를 곱하면 바퀴 토크, r_wheel 로 나누면 구동력이다.
    kT 가 큰 모터(낮은 kV)일수록 같은 전류에서 가속이 크다.
    """
    raise NotImplementedError('a_max: 하드웨어·컨트롤 담당 구현 필요')
