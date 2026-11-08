---
description: 전체 테스트를 돌리고 결과를 쉬운 말로 설명한다
---

`python3 -m pytest -q` 를 실행하고 결과를 설명해 주세요.

- 개수를 알려 주세요: xfailed(아직 구현 안 함), xpassed(구현했고 통과), failed(구현했는데 틀림).
- failed가 있으면 하나씩, 어느 함수의 어떤 상황이 왜 틀렸는지 설명하고 docstring의 어느 부분과 다른지 짚어 주세요.
- 부호 문제로 보이면 docs/interfaces.md 의 약속과 비교해 주세요.
- 코드를 고치기 전에 무엇을 고칠지 먼저 말해 주세요. 테스트의 기대값은 고치지 마세요.
- pytest는 ROS를 쓰지 않으므로 `ROS_DOMAIN_ID` 설정이 필요 없습니다. `test_ros_domain.py` 가 실패하면 launch, 스크립트, 문서 중 `ROS_DOMAIN_ID=2` 가 빠진 곳을 찾아 주세요.
$ARGUMENTS
