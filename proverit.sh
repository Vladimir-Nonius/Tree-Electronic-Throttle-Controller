#!/usr/bin/env bash
# Перед каждым коммитом. Всё из PRAVILA.md, что может проверить машина: ~15 секунд. Код 0: можно коммитить.
cd "$(dirname "$0")" || exit 1
unset CARGO_TARGET_DIR  # с общей папкой сборки проверилась бы чужая копия программы
L=$(mktemp -d); beda=0
shag() { local imya=$1; shift; if "$@" > "$L/log" 2>&1; then echo "да   $imya"; else echo "НЕТ  $imya"; tail -15 "$L/log"; beda=1; fi; }
v() { local d=$1; shift; (cd "$d" && "$@"); }
netu() { ! "$@"; }

shag "формат ядра"                       v firmware/core cargo fmt --check
shag "формат стенда"                     v firmware/bench cargo fmt --check
shag "ядро без замечаний"                v firmware/core cargo clippy -q --release --locked --all-targets -- -D warnings
shag "стенд собирается без замечаний"    v firmware/bench cargo clippy -q --release --locked -- -D warnings
shag "проверки и живая сессия такт в такт" v firmware/core cargo test -q --release --locked

# что лежит в git, вместе с тем, что вот-вот туда ляжет
git ls-files -co --exclude-standard > "$L/vse"
shag "имена без old, new, fin, copy, 2" netu grep -nE '(_|-)(old|new|fin|copy|bak|tmp)[._-]|[a-z]2\.(rs|py|md)$' "$L/vse"
shag "файлы не больше 5 МБ"              netu sh -c "tr '\n' '\0' < '$L/vse' | xargs -0 -I{} find {} -size +5M | grep ."
# личное: общие приметы и свой список, который лежит вне репозитория, по одной на строку
{ printf '%s\n' '@gmail' '@yandex' '@mail\.ru' '/home/[a-z]'; cat ~/.config/tetc-lichnoe 2>/dev/null; } > "$L/lichnoe"
shag "без личного"                       netu sh -c "tr '\n' '\0' < '$L/vse' | xargs -0 grep -naHE -f '$L/lichnoe' | grep -v '^proverit.sh:' | cut -c1-120 | grep ."
shag "ссылки в бумагах живые"            python3 -I - "$L/vse" <<'PY'
import os, re, sys
bad = [f'{f}: {a}' for f in open(sys.argv[1]).read().split('\n') if f.endswith('.md') and os.path.exists(f)
       for a in re.findall(r'\]\(([^)#]+?)(?:#[^)]*)?\)', open(f).read()) if '://' not in a and not os.path.exists(os.path.join(os.path.dirname(f), a))]
sys.exit('\n'.join(bad) or 0)
PY
shag "реестр переменных сходится с кодом" python3 -I docs/variables_check.py
shag "архитектура, схема, требования и реестр совпадают" python3 -I docs/architecture_check.py
shag "язык документов по словарю"         python3 -I docs/language_check.py
shag "программа: имена, числа, входы и выходы как в документах" python3 -I docs/names_check.py
s() { git ls-files -co --exclude-standard -- '*.rs' | tr '\n' '\0' | xargs -0 cat | wc -l; }
m=$(git rev-parse -q --verify main || git rev-parse -q --verify origin/main)  # в чужой копии ветки main может не быть
[ -n "$m" ] && echo "     строк Rust: $(s), в main было $(git ls-tree -r --name-only "$m" | grep '\.rs$' | while read -r f; do git show "$m:$f"; done | wc -l)"
rm -rf "$L"
[ $beda = 0 ] && echo "МОЖНО КОММИТИТЬ" || { echo "РАНО"; exit 1; }
