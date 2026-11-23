# 常用入口。所有目标都从仓库根开始，且不改动只读的旧仓库。
.PHONY: help migrate build test audit check clean

help:
	@echo "make migrate  # 把 R7/R8 代码搬进来（幂等，源仓库只读）"
	@echo "make build    # 构建全部包"
	@echo "make test     # C++ + Python + 规则漂移检测"
	@echo "make audit    # 只读审计旧仓库"
	@echo "make check    # 规则/类别镜像漂移检测"
	@echo "make clean    # 删除构建产物（build/ install/ log/）"

migrate:
	./scripts/migrate_all_r7.sh
	python3 scripts/migrate_r8.py

build:
	./scripts/build_common.sh

test:
	./scripts/test_all.sh

audit:
	./scripts/audit_legacy.sh

check:
	python3 field/generators/gen_rules.py --check
	python3 field/generators/gen_tower_classes.py --check

clean:
	rm -rf build/ install/ log/
