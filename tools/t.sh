#!/bin/sh
# Quiet test run: prints only build errors, failing tests and the summary line.
#   tools/t.sh                 all tests
#   tools/t.sh Thing           only tests whose name contains "Thing"
cd "$(dirname "$0")/.." || exit 1
f=""
[ -n "$1" ] && f="--filter FullyQualifiedName~$1"
dotnet test --nologo $f 2>&1 | grep -E " error |\[FAIL\]|Failed |Neúspěšné|Chybová zpráva|^   [^ ]|Assert.|Expected|Actual|at Saltopto.Tests|Úspěšné!|Passed!|Failed!" | grep -v "warning" | head -40
