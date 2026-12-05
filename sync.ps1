# AI_world の Kaido を、このリポジトリの Packages\com.exor0110.kaido へ写す（.meta ごと。写し先にしか無い物は消す）。
# 何もつけずに実行すると、何が変わるかを出すだけ。 -Apply をつけると実際に写す。
#   .\sync.ps1          … 確認だけ
#   .\sync.ps1 -Apply   … 写す
param([switch]$Apply)

if (-not (Test-Path 'E:\VRChatProjects\AI_world\Assets\Kaido\package.json')) { Write-Error '写し元の Kaido が見つかりません'; exit 1 }
if (-not (Test-Path 'C:\Users\user\Projects\Kaido-vpm\.git')) { Write-Error '写し先のリポジトリが見つかりません'; exit 1 }

if ($Apply) {
    robocopy 'E:\VRChatProjects\AI_world\Assets\Kaido' 'C:\Users\user\Projects\Kaido-vpm\Packages\com.exor0110.kaido' /MIR /NJH /NJS /NDL /NP
} else {
    robocopy 'E:\VRChatProjects\AI_world\Assets\Kaido' 'C:\Users\user\Projects\Kaido-vpm\Packages\com.exor0110.kaido' /MIR /L /NJH /NJS /NDL /NP
    Write-Host '（確認だけ。写すには -Apply をつける）'
}
if ($LASTEXITCODE -ge 8) { Write-Error "robocopy が失敗しました ($LASTEXITCODE)"; exit 1 }
exit 0
