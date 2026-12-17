# resources

코드가 아닌 결과물(발표 자료, 3D 모델, 사진·영상 등)을 모아 두는 곳이다.

| 폴더 | 무엇 |
| --- | --- |
| [presentation/](presentation/) | 발표 자료 (PDF, PPTX) |
| [cad/](cad/README.md) | 미들섀시, 카메라 마운트, WiFi 안테나 마운트 3D 모델 (STL). 조립과 출력 방법은 그 안의 README |
| [photos/](photos/) | 차량 사진 |

| 파일 | 내용 |
| --- | --- |
| [presentation/team2_final_presentation_2026-12-17.pdf](presentation/team2_final_presentation_2026-12-17.pdf) | 12/17 최종 발표 (데굴데굴, 45쪽). 구글 슬라이드에서 만든 최종본 |
| [presentation/team2_presentation_draft_2026-12-16.pptx](presentation/team2_presentation_draft_2026-12-16.pptx) | 12/16 로컬 초안 (F1TENTH 템플릿, 20장). 최종본은 위 PDF |
| [presentation/figures/](presentation/figures/) | 발표에 쓴 그림: 섀시·크래들·마운트 STL 렌더, git 브랜치 분기도(`branch_graph.py` 로 그림) |
| [photos/final_car_front_2026-12-17.jpg](photos/final_car_front_2026-12-17.jpg), [final_car_top_2026-12-17.jpg](photos/final_car_top_2026-12-17.jpg) | 최종 차량. 앞에서, 위에서 (날짜는 최종 발표일) |

<details><summary>파일 넣는 규칙 (이름, 크기, 새 폴더)</summary>

- 이름은 영어 소문자, 숫자, `_`, `-` 만 쓴다. 띄어쓰기와 한글은 쓰지 않는다 (터미널과 링크에서 깨진다).
- 형식: `<무엇>_<세부>_<날짜>.<확장자>`. 예: `team2_final_presentation_2026-12-17.pdf`, `lidar_mount_v2.stl`.
- 같은 내용의 PDF 와 PPTX 는 확장자만 다르게 같은 이름으로 둔다.
- 파일 하나가 50 MB 를 넘으면 GitHub 가 경고하고, 100 MB 를 넘으면 푸시가 막힌다. 큰 영상은 공유 드라이브에 올리고 여기에는 링크만 적는다.
- `.step` 은 `.gitignore` 가 막는다 (레포 루트의 조립 모델이 15 MB). STL 은 커밋한다.
- 사진은 `photos/`, 영상 링크는 `videos.md` 처럼 종류마다 폴더나 파일을 새로 만들고, 위 표에 한 줄 추가한다.

</details>
