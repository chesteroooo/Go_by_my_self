# robot_integration — Phase 1
#
# 車端有兩個 Python：
#   PY312  contract harness / agent（需 3.10+，不能 import rospy）
#   PY38   ros_bridge（系統 Python，rospy 綁在這裡）—— Phase 2 才會用到
#
# 覆寫方式：make test PY312=/path/to/python3

PY312 ?= $(HOME)/.local/py312/bin/python3
PY38  ?= /usr/bin/python3

BRIDGE_SOCKET ?= /tmp/gbm-ros-bridge.sock
LEDGER        ?= state/python-agent-ledger.json

.PHONY: help doctor verify-contract verify-contract-remote test dev-bridge dev-agent clean

help:
	@echo "make doctor                 檢查兩個 Python 版本與相依"
	@echo "make verify-contract        驗證 vendored contract 未漂移（本地）"
	@echo "make verify-contract-remote 另外比對 GitHub 上的 pinned commit"
	@echo "make test                   跑 Phase 1 全部測試（不連車）"
	@echo "make dev-bridge             起 mock bridge（前景）"
	@echo "make dev-agent              起 agent 接 mock bridge（需先起 bridge）"

doctor:
	@echo "== agent Python (需 3.10+) =="
	@$(PY312) -c "import sys; v=sys.version_info; \
	  print('  %s  %d.%d.%d' % (sys.executable, v.major, v.minor, v.micro)); \
	  sys.exit(0 if v >= (3,10) else 1)" \
	  || (echo "  ✗ agent 需要 Python 3.10+"; exit 1)
	@echo "  ✓ ok"
	@echo "== bridge Python (Phase 2 需可 import rospy) =="
	@$(PY38) -c "import sys; v=sys.version_info; \
	  print('  %s  %d.%d.%d' % (sys.executable, v.major, v.minor, v.micro))" || true
	@$(PY38) -c "import rospy; print('  ✓ rospy 可用')" 2>/dev/null \
	  || echo "  · rospy 不可用（Phase 1 不需要；Phase 2 必須）"

verify-contract:
	@$(PY312) verify_contract.py

verify-contract-remote:
	@$(PY312) verify_contract.py --remote

test: verify-contract
	@$(PY312) -m unittest discover -s tests -p 'test_*.py'

dev-bridge:
	@GBM_BRIDGE_SOCKET=$(BRIDGE_SOCKET) MOCK_LEG_DURATION_S=$${MOCK_LEG_DURATION_S:-30} \
	  $(PY312) ros_bridge/mock_bridge.py

# agent 需要 identity 才會啟動（沒有就 fail closed，這是正確行為）。
# 這裡只示範參數形狀，不含任何真值。
dev-agent:
	@GBM_BRIDGE_SOCKET=$(BRIDGE_SOCKET) PYTHON_AGENT_ADAPTER=mock-bridge \
	  PYTHON_AGENT_LEDGER=$(LEDGER) GATEWAY_DEPLOY_ENV=local \
	  $(PY312) agent/agent.py

clean:
	@find . -name __pycache__ -type d -exec rm -rf {} + 2>/dev/null || true
	@rm -f $(BRIDGE_SOCKET)
	@echo "cleaned"
