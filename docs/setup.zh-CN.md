[English](setup.md) | 简体中文

本指南安装并验证 litearm-force-accuracy。

# 安装

## 前置条件

- Python 3.9 或更高版本
- Git

## 1. 安装依赖

```bash
pip install -e ".[test]"
```

## 2. 验证

```bash
pytest
```

预期结果：全部测试通过。

## 故障排查

**`pytest` 报告没有测试**

请在仓库根目录运行，以便 `testpaths` 设置生效。
