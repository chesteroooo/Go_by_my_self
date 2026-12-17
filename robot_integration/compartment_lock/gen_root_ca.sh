#!/usr/bin/env bash
# 重新產生 root_ca.h（網站換 TLS 憑證商時才需要）
set -euo pipefail
cd "$(dirname "$0")"
{
  echo "// 網站 robot-api 的 TLS 根憑證（由 gen_root_ca.sh 從系統憑證庫產生，勿手改）"
  echo "// 目前鏈：supabase.co ← WE1 ← GTS Root R4（GlobalSign Root CA 交叉簽）"
  echo "// 另附 GTS Root R1、ISRG Root X1：Supabase 換憑證商時不必重燒。"
  echo "#pragma once"
  echo "static const char ROOT_CA_PEM[] ="
  for f in GTS_Root_R4 GlobalSign_Root_CA GTS_Root_R1 ISRG_Root_X1; do
    sed 's/.*/"&\\n"/' "/etc/ssl/certs/$f.pem"
  done
  echo ";"
} > root_ca.h
echo "wrote root_ca.h"
