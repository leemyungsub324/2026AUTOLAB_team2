# VS Code 작업 환경 — Ubuntu 노트북

Windows + WSL 이면 [vscode_wsl.md](vscode_wsl.md) 를 본다.

**한 번만 설정하면**: 노트북 VS Code 에서 젯슨 파일·터미널을 바로 쓰고, 비밀번호 없이 접속하고, 젯슨에서 `git pull/push` 가 된다.

---

## 1. 왜 이렇게 하나

| 지금 | 바꾸면 |
| --- | --- |
| 젯슨에 모니터·키보드 연결 | 내 노트북 화면에서 젯슨 작업 (Remote-SSH) |
| 접속마다 비밀번호 | 처음 한 번만 |
| 터미널에서 `git add/commit/push` 를 외워서 | 버튼으로. 바뀐 줄이 색으로 보인다 |
| 젯슨에서 push 하려면 GitHub 비밀번호 | 내 노트북 키를 빌려 쓴다 (비밀번호 불필요) |

젯슨에 VS Code 를 직접 깔지 않는 이유: Orin Nano 메모리가 8 GB 라서, VS Code 와 카메라 녹화를 같이 돌리면 부족하다.

## 2. 설치

```bash
sudo snap install code --classic        # VS Code 설치
```

VS Code 확장(왼쪽 네모 아이콘)에서 설치:
- **Remote - SSH** (Microsoft): 젯슨 접속
- **GitHub Pull Requests** (GitHub): PR 보기·만들기

## 3. SSH 키 만들고 GitHub 에 등록 (처음 한 번)

```bash
ls ~/.ssh/id_ed25519.pub || ssh-keygen -t ed25519      # 키가 없으면 만든다. 질문은 Enter 만
cat ~/.ssh/id_ed25519.pub                               # 출력 한 줄을 복사
```

github.com → 프로필 → **Settings → SSH and GPG keys → New SSH key** → 붙여 넣기.
레포가 비공개이므로 총괄에게 **collaborator 초대**를 받아야 한다.

```bash
ssh -T git@github.com          # "Hi <아이디>!" 가 나오면 성공
```

## 4. 젯슨 접속 설정

`~/.ssh/config` 에 추가한다 (`code ~/.ssh/config` 로 열면 된다).

```
Host car
  HostName 10.254.193.121
  User hyu
  ForwardAgent yes
```

- `ForwardAgent yes` = 매번 `ssh -A` 를 친 것과 같다. 젯슨에서 내 키로 GitHub 에 접근한다.
- 젯슨 IP 가 바뀌면 `HostName` 만 고친다. 젯슨에서 `hostname -I` 로 확인.

비밀번호를 마지막으로 한 번만 입력하고 키를 등록한다.

```bash
ssh-add ~/.ssh/id_ed25519      # 에이전트에 키 올리기 (Ubuntu 는 로그인하면 보통 자동)
ssh-copy-id car                # 젯슨 비밀번호를 한 번 묻는다
ssh car 'ssh -T git@github.com'   # 비밀번호 없이 접속되고 "Hi <아이디>!" 면 끝
```

IP 가 바뀌어도 `ssh-copy-id` 는 다시 하지 않는다. 키는 젯슨에 남아 있다.

## 5. VS Code 로 젯슨 열기

1. `F1` → **Remote-SSH: Connect to Host** → `car`
2. **Open Folder** → `/home/hyu/2026AUTOLAB_team2`
3. 터미널(`` Ctrl+` ``)이 곧 젯슨 터미널이다

## 6. VS Code 에서 Git 쓰기

| 하고 싶은 것 | 방법 |
| --- | --- |
| 바뀐 파일 보기 | 왼쪽 **소스 제어** 아이콘. 파일을 누르면 바뀐 줄이 좌우로 비교된다 |
| 내 브랜치 만들기 | 왼쪽 아래 브랜치 이름 클릭 → **Create new branch** (예: `camera/lane-train`) |
| 커밋 | 올릴 파일만 `+` → 메시지 입력 → **Commit** |
| 올리기 / 받기 | **Sync Changes** 버튼 (push + pull) |
| PR 만들기 | GitHub Pull Requests 아이콘 → **Create Pull Request** |

규칙: main 에 직접 올리지 않는다. 1인 1브랜치, PR 로 합친다. `bags/`, 모델, `.venv*` 는 올리지 않는다.

**젯슨은 여러 명이 같은 폴더를 쓴다.** 작업 전 왼쪽 아래 브랜치가 내 것인지, 소스 제어에 남의 변경이 없는지 먼저 본다.

## 7. 꿀팁: md 파일은 미리보기로

`.md` 파일을 열고 **`Ctrl+Shift+V`** (옆에 띄우기 **`Ctrl+K` → `V`**). 표·제목·체크박스가 정리되어 보인다. 이 문서도 그렇게 보면 된다.

## 8. 막힐 때

| 증상 | 해결 |
| --- | --- |
| `Permission denied (publickey)` (GitHub) | 3번 키 등록, collaborator 초대 확인. `ssh-add -l` 에 키가 있는지 |
| 젯슨에서만 GitHub 가 안 된다 | config 에 `ForwardAgent yes` 가 있는지. VS Code 창을 닫고 다시 접속 |
| 접속이 안 된다 | 같은 와이파이인지, 젯슨 IP 가 바뀌었는지 (`hostname -I`) |
| `REMOTE HOST IDENTIFICATION HAS CHANGED` | 젯슨을 다시 설치했거나 IP 가 다른 기기로 갔다. `ssh-keygen -R 10.254.193.121` 후 다시 접속 |
