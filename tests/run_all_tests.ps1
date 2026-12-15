$ErrorActionPreference = "Stop"

Write-Host "=== Running Nav2027 C99 Host Simulation & Unit Tests via WSL gcc ==="
wsl bash /mnt/e/gcs-gold-medal-main/yyb_stm32/tests/run_all_tests.sh
if ($LASTEXITCODE -ne 0) {
    throw "Host C99 test suite failed with exit code $LASTEXITCODE"
}
