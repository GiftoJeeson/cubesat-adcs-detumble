# Run all tests: build the C wrapper, Python unit tests, then the C unit tests
gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -Icore core/bdot.c sim/bdot_host.c -o sim/bdot_host.exe
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD FAILED: bdot_host"; exit 1 }

python -m unittest discover -s tests
if ($LASTEXITCODE -ne 0) { Write-Host "PYTHON TESTS FAILED"; exit 1 }

gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -Icore core/bdot.c tests/test_bdot.c -o tests/test_bdot.exe
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD FAILED: test_bdot"; exit 1 }

.\tests\test_bdot.exe
if ($LASTEXITCODE -ne 0) { exit 1 }

gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -Icore core/adcs_link.c tests/test_adcs_link.c -o tests/test_adcs_link.exe
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD FAILED: test_adcs_link"; exit 1 }

.\tests\test_adcs_link.exe
if ($LASTEXITCODE -ne 0) { exit 1 }

gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -Icore core/bdot.c core/adcs_link.c core/adcs_app.c tests/test_adcs_app.c -o tests/test_adcs_app.exe -lm
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD FAILED: test_adcs_app"; exit 1 }

.\tests\test_adcs_app.exe
exit $LASTEXITCODE