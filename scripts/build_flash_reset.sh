#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf '用法：%s [--build-only]\n' "${0##*/}"
    printf '无参数：确认动力已物理隔离后运行，直接编译、烧录、复位并核对 Profile。\n'
    printf '%s\n' '--build-only  只编译和检查镜像，不连接 RK 或 HPM。'
}

if (( $# > 1 )); then usage >&2; exit 2; fi
if (( $# == 1 )); then
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --power-isolated|--build-only) ;;
        *) usage >&2; exit 2 ;;
    esac
fi

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
elf=build/hpm-release/output/dcu.elf
python3 scripts/dcu.py build --preset hpm-release
digest=$(sha256sum -- "$elf")
digest=${digest%% *}
expected=$(scripts/gdb.sh -q -batch "$elf" -ex 'printf "%u %u", dcu_profile.readiness.profile_id, dcu_profile.readiness.revision')
[[ $expected =~ ^[0-9]+\ [0-9]+$ ]] || { echo '无法从待写 ELF 读取 Profile，停止。' >&2; exit 1; }
printf '镜像：%s\nSHA-256：%s\nProfile ID / revision：%s\n' "$elf" "$digest" "$expected"
if [[ ${1:-} == --build-only ]]; then exit 0; fi

ec() {
    ssh -n -o BatchMode=yes -o ConnectTimeout=5 wg3_1 /opt/etherlab/bin/ethercat "$@"
}
idle_master() {
    local state
    state=$(ec master -m 0) || return 1
    grep -Eq '^ *Phase: Idle$' <<< "$state" && grep -Eq '^ *Active: no$' <<< "$state"
}
hpm_preop() {
    local slave
    slave=$(ec slaves -m 0 -p 0 -v) || return 1
    grep -Eq '^State: PREOP$' <<< "$slave" &&
        grep -Eq '^ *Vendor Id: *0x00010000$' <<< "$slave" &&
        grep -Eq '^ *Product code: *0x00000002$' <<< "$slave"
}
if ! idle_master || ! hpm_preop; then
    echo '未确认 wg3_1 主站空闲且目标 HPM 在 PREOP；未烧录。' >&2
    exit 1
fi

python3 scripts/dcu.py flash --preset hpm-release --archived-image "$elf" "$digest" \
    --confirm-target RESET_TARGET --reset-run

# 启动后只重试只读查询；任何情况都不重复烧录。
for ((attempt=0; attempt<10; ++attempt)); do
    if ! idle_master; then break; fi
    if hpm_preop && id=$(ec upload -m 0 -p 0 -t uint32 0x2100 4) &&
        rev=$(ec upload -m 0 -p 0 -t uint32 0x2100 5); then
        actual="${id##* } ${rev##* }"
        if [[ $actual == "$expected" ]]; then
            printf '烧录并复位成功：从站 PREOP，Profile ID / revision：%s。\n' "$actual"
            exit 0
        fi
        printf 'Profile 不匹配：期望 %s，实读 %s。\n' "$expected" "$actual" >&2
        break
    fi
    sleep 1
done
echo '烧录和复位已完成，但主站只读核对未通过；不重新烧录。' >&2
exit 1
