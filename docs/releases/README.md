# Release 说明

推送 `v*` 标签（例如 `v0.1.0`）时，GitHub Actions 会编译并创建 Release。

Release 正文优先读取版本对应的 Markdown：

```
docs/releases/<tag>/README.md
```

例如 `v0.1.0` 使用 `docs/releases/v0.1.0/README.md`。文件存在时通过
`gh release create --notes-file` 写入正文；不存在时回退到 GitHub 自动生成的
release notes（`--generate-notes`）。

可以在这里按版本新建目录并写入说明，例如：

~~~~markdown
# Monado v0.1.0

## 安装

~~~bash
sudo pacman -U monado.pkg.tar.zst
~~~

## 变更

- ...
~~~~
