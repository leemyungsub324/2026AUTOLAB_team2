"""2조의 ROS 도메인. 같은 네트워크의 다른 팀과 토픽이 섞이지 않게 한다.

바꾸려면 scripts/record_bag.sh, scripts/setup.sh 와 문서의 값도 함께 바꾼다.
(src/bringup/test/test_ros_domain.py 가 어긋난 곳을 잡아 준다.)
"""
ROS_DOMAIN_ID = '2'
