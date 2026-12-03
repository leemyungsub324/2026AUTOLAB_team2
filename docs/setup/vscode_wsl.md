# VS Code 작업 환경 — Windows + WSL

Ubuntu 노트북이면 [vscode_ubuntu.md](vscode_ubuntu.md) 를 본다. 이유와 Git 사용법(1, 6, 7번)은 그 문서와 같다.

**한 번만 설정하면**: 노트북 VS Code 에서 젯슨 파일·터미널을 바로 쓰고, 비밀번호 없이 접속하고, 젯슨에서 `git pull/push` 가 된다.

---

## 0. 꼭 알 것: VS Code 는 Windows 쪽 SSH 를 쓴다

- VS Code 는 WSL 이 아니라 **Windows** 에서 돈다. Remote-SSH 는 Windows 의 `C:\Users\<이름>\.ssh\` 설정과 키를 쓴다.
- WSL 안에서 만든 키·config 는 VS Code 가 못 본다.
- WSL 터미널에서 `ssh -A` 만 치면 키가 안 넘어간다. WSL 은 에이전트가 자동으로 켜지지 않아서 넘길 키가 없다.

→ **아래 설정은 전부 Windows PowerShell 에서 한다.** WSL 은 젯슨 접속에 필요 없다.

## 1. 설치

- VS Code: code.visualstudio.com 에서 Windows 용
- 확장: **Remote - SSH**, **GitHub Pull Requests**

## 2. SSH 키 + 에이전트 (PowerShell)

**관리자 PowerShell** 에서 한 번만 (Windows 에이전트를 자동 시작으로):

```powershell
Get-Service ssh-agent | Set-Service -StartupType Automatic
Start-Service ssh-agent
```

**일반 PowerShell** 에서:

```powershell
if (!(Test-Path ~\.ssh\id_ed25519.pub)) { ssh-keygen -t ed25519 }   # 키가 없으면 만든다. 질문은 Enter 만
ssh-add $env:USERPROFILE\.ssh\id_ed25519                           # 에이전트에 키 올리기 (재부팅해도 유지)
Get-Content ~\.ssh\id_ed25519.pub                                  # 출력 한 줄을 복사
```

github.com → **Settings → SSH and GPG keys → New SSH key** → 붙여 넣기. 비공개 레포라 총괄에게 **collaborator 초대**를 받는다.

```powershell
ssh -T git@github.com          # "Hi <아이디>!" 면 성공
```

## 3. 젯슨 접속 설정

`C:\Users\<이름>\.ssh\config` 에 추가한다 (`code $env:USERPROFILE\.ssh\config`).

```
Host car
  HostName 10.254.193.121
  User hyu
  ForwardAgent yes
```

`ForwardAgent yes` = 매번 `ssh -A` 를 친 것과 같다. IP 가 바뀌면 `HostName` 만 고친다 (젯슨에서 `hostname -I`).

Windows 에는 `ssh-copy-id` 가 없으므로 이 한 줄로 대신한다. 젯슨 비밀번호를 마지막으로 한 번 묻는다.

```powershell
Get-Content ~\.ssh\id_ed25519.pub | ssh car "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
ssh car "ssh -T git@github.com"       # 비밀번호 없이 접속되고 "Hi <아이디>!" 면 끝
```

IP 가 바뀌어도 이 등록은 다시 하지 않는다.

## 4. VS Code 로 젯슨 열기

1. `F1` → **Remote-SSH: Connect to Host** → `car` → 플랫폼을 물으면 **Linux**
2. **Open Folder** → `/home/hyu/2026AUTOLAB_team2`
3. 터미널(`` Ctrl+` ``)이 곧 젯슨 터미널이다

Git 버튼 사용법, 브랜치 규칙, md 미리보기(`Ctrl+Shift+V`)는 [vscode_ubuntu.md](vscode_ubuntu.md) 6, 7번.

## 5. WSL 터미널에서도 `ssh car` 를 쓰고 싶으면 (선택)

WSL 은 Windows 키를 못 쓰므로 WSL 안에서 따로 한다.

```bash
ssh-keygen -t ed25519                                         # WSL 용 키 (GitHub 에도 따로 등록)
echo 'eval "$(ssh-agent -s)" >/dev/null; ssh-add -q ~/.ssh/id_ed25519 2>/dev/null' >> ~/.bashrc   # 터미널마다 에이전트 켜기
cp /mnt/c/Users/<이름>/.ssh/config ~/.ssh/config              # 접속 설정은 그대로 복사
ssh-copy-id car                                               # WSL 키도 젯슨에 등록
```

젯슨 작업만 할 거면 이 단계는 건너뛰고 VS Code 만 쓴다.

## 6. 막힐 때

| 증상 | 해결 |
| --- | --- |
| `ssh-add` 가 `Error connecting to agent` | 2번 관리자 PowerShell 명령을 안 했다 |
| 젯슨에서만 GitHub 가 안 된다 | config 에 `ForwardAgent yes`, PowerShell 에서 `ssh-add -l` 에 키가 있는지. VS Code 창을 닫고 다시 접속 |
| VS Code 가 비밀번호를 계속 묻는다 | WSL 쪽 키만 등록했다. 3번을 PowerShell 에서 다시 |
| 접속이 안 된다 | 같은 와이파이인지, 젯슨 IP 가 바뀌었는지 |
