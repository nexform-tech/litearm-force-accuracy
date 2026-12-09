English | [简体中文](setup.zh-CN.md)

This guide installs and verifies litearm-force-accuracy.

# Setup

## Prerequisites

- Python 3.9 or newer
- Git

## 1. Install dependencies

```bash
pip install -e ".[test]"
```

## 2. Verify

```bash
pytest
```

Expected result: all tests pass.

## Troubleshooting

**`pytest` reports no tests**

Run it from the repository root so the `testpaths` setting applies.
