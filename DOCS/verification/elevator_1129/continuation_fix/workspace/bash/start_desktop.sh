#!/usr/bin/env bash
cd /home/koko-chan-nuc/kuwa_ws2 || exit 1
printf '%s\n' 'kuwa_ws2 エレベーター起動' '先にランチャー2で実機のセンサー・駆動・自己位置推定・Nav2を起動してください。' ''
bash bash/start.sh
launch_status=$?
printf '\n終了コード: %s\n' "$launch_status"
if [ "$launch_status" -ne 0 ]; then
    printf '%s\n' '上のエラーを確認してください。設定手順: ~/kuwa_ws2/LOCAL_SETUP.md'
fi
read -r -p 'Enterキーで閉じます。' _close
exit "$launch_status"
