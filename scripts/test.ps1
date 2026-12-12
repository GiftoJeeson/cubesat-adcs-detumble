# Run all tests: build the C wrapper, Python unit tests, then the C unit tests
gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -Icore core/bdot.c sim/bdot_host.c -o sim/bdot_host.exe
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD FAILED: bdot_host"; exit 1 }

python -m unittest discover -s tests
if ($LASTEXITCODE -ne 0) { Write-Host "PYTHON TESTS FAILED"; exit 1 }

gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -Icore core/bdot.c tests/test_bdot.c -o tests/test_bdot.exe
if ($LASTEXITCODE -ne 0) { Write-Host "BUILD FAILED: test_bdot"; exit 1 }

.\tests\test_bdot.exe
exit $LASTEXITCODE