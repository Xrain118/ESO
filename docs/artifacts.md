# 实验归档存储与恢复

2026-11-30 起，大型录包、运行二进制和旧日志备份保存在 Git 仓库之外；文档、接口说明、参数字典、验收报告、图表、复算脚本及原始哈希清单继续保留。此次迁移仅改变存储位置，没有修改任何归档内容或验收结论。

## 存储位置

- 本机归档根目录：`/home/ubuntu/ESO-artifacts/simple-quadcopter-20261130`。
- 目录内保留完整的 `docs/evidence/...` 和 `docs/maintenance/...` 相对路径。
- [机器可读索引](artifact_manifest.json)：54 个文件的原路径、字节数、SHA-256 和本机 `file://` 地址。
- [SHA-256 校验清单](artifact_SHA256SUMS)：可以在归档根目录执行 `sha256sum -c SHA256SUMS`。
- 当前只完成本机迁移，尚无共享下载地址；索引的 `download_url` 和 `shared_download_base_url` 均为 `null`。本机地址不能用于其他电脑下载，也不构成异机备份。迁移到云盘或对象存储后，再填写真实共享地址。

归档共 2,011,720,317 bytes（约 1.87 GiB），其中 44 个此前由 Git 跟踪，另 10 个此前尚未跟踪。本次 54 个文件均在复制后通过字节数和 SHA-256 校验，才移除工作区原件。归档根目录另有独立的 `manifest.json` 与 `SHA256SUMS`，迁移前文档副本和操作记录位于 `/home/ubuntu/ESO-artifacts/migration-20261130`。

## 按需恢复与复算

在仓库根目录执行，工具仅使用 Python 标准库：

```bash
# 查看归档索引；验证仓库外全部归档
python3 tools/artifacts.py list
python3 tools/artifacts.py verify

# 仅恢复一组归档到原来的相对路径，然后运行该组原有复算命令
python3 tools/artifacts.py restore --prefix docs/evidence/g5_v2_20261128
python3 tools/artifacts.py verify --location workspace --prefix docs/evidence/g5_v2_20261128

# 也可以精确恢复单个文件，或重复指定 --prefix
python3 tools/artifacts.py restore --prefix docs/evidence/stage6/t12.tar.gz

# 需要全部历史证据或恢复旧日志时，显式恢复全部归档
python3 tools/artifacts.py restore --all

# 另一台电脑先取得归档目录，再指定当地存储根目录
python3 tools/artifacts.py restore --source-root /path/to/ESO-artifacts/simple-quadcopter-20261130 --all
```

恢复前后都会验证字节数和 SHA-256；已有同内容文件会跳过，已有不同内容文件会报错，绝不覆盖。恢复后的压缩包由 `.gitignore` 排除；恢复全部会重新占用约 1.87 GiB 工作区空间。工具只复制归档，不解压、不执行归档内程序。

完成恢复后，按相应报告加载 ROS／工作区环境，再运行原来的 `tar`、`replay.py` 或分析命令。具体入口：

- [G5 v2 二十场复算](evidence/g5_v2_20261128/README.md)：先恢复 `docs/evidence/g5_v2_20261128`。
- [力矩撤载专项复算](evidence/torque_unload_20261128/README.md)：先恢复 `docs/evidence/torque_unload_20261128`；涉及历史对照时再恢复 `docs/evidence/stage6`。
- [阶段 6](stage6_g5_report.md)：先恢复 `docs/evidence/stage6`；涉及更早历史录包时按报告补齐相应目录。
- [旧日志恢复](maintenance/cleanup_20261128/README.md)：先执行 `restore --all`，再按原说明运行 `restore_logs.py`。

`docs/evidence/` 和 `docs/maintenance/` 内的原始说明、脚本、指标和清单保持原样，避免破坏其历史哈希；其中旧压缩包相对链接和文件路径用于恢复后的本地复现。它们不再代表 GitHub 上可直接下载的文件。新增实验打包脚本仍可写原路径，但归档必须另外复制到外部存储，校验并更新索引，不能只提交报告后丢弃本机录包。

## Git 与 LFS 的边界

当前索引不再跟踪这些归档，旧 LFS 跟踪规则已移除。历史提交、其他分支和本地 `.git/lfs` 缓存未清理，因此本次迁移不会缩小既有 Git 历史，也不会减少 GitHub LFS 配额。本机归档仍占用磁盘，移出仓库不等于释放整机空间。

后续若需要缩小历史，应先完成异机备份，再单独规划历史重写和协作者迁移。GitHub 上的 LFS 对象不会因移除引用自动释放配额，参见 [GitHub 官方说明](https://docs.github.com/en/repositories/working-with-files/managing-large-files/removing-files-from-git-large-file-storage)。

## 归档索引

下表定位具体归档。完整 SHA-256 和本机取回地址以 [JSON 清单](artifact_manifest.json) 为准。

| 原相对路径 | MiB | SHA-256 |
|---|---:|---|
| <a id="artifact-5b6c3303e93d8833"></a>`docs/evidence/g5_v2_20261128/flights-1301.tar.gz` | 67.92 | `5b6c3303e93d88337a3195004a3b1e391340cc18e147cc9a091a84a25741287d` |
| <a id="artifact-2932f5cf0c973553"></a>`docs/evidence/g5_v2_20261128/flights-1302.tar.gz` | 68.13 | `2932f5cf0c97355385971b6d5f60d4354c0d6539e4633c07cddf156873ea583e` |
| <a id="artifact-0dea1e93d546736a"></a>`docs/evidence/g5_v2_20261128/flights-1303.tar.gz` | 68.32 | `0dea1e93d546736a32076a1f0e8be5faef5e746d00d3f3d255f5a1d033ada089` |
| <a id="artifact-236e81da6f933db2"></a>`docs/evidence/g5_v2_20261128/flights-1304.tar.gz` | 68.44 | `236e81da6f933db2ba914d079fbaf8a3cd07bcba6df25f100022df30df77d4ee` |
| <a id="artifact-f7cc0720bf106c32"></a>`docs/evidence/g5_v2_20261128/flights-1305.tar.gz` | 68.65 | `f7cc0720bf106c326538ecec95b059dc1db9437518d6f7caa523f99d59a46962` |
| <a id="artifact-92a3185865c1c0f7"></a>`docs/evidence/g5_v2_20261128/runtime-binaries.tar.gz` | 25.16 | `92a3185865c1c0f7a6e21bf6e22b106fabfe7b505ece16d66f3b5d4cf2e69817` |
| <a id="artifact-07dd6f7365de2858"></a>`docs/evidence/g5_v2_20261128/source.tar.gz` | 0.48 | `07dd6f7365de2858ab30304bdc4c9cac6a39e10715d11633b94af0d2ce0d9b22` |
| <a id="artifact-084c536e78bcb404"></a>`docs/evidence/stage2/x500-stage2.tar.gz` | 10.09 | `084c536e78bcb4046610dae07c1fd3b122b960f45c9dea6a38dc3dc4386aea84` |
| <a id="artifact-f1e325bff1c7393b"></a>`docs/evidence/stage3/before_firmware_change.tar.gz` | 18.54 | `f1e325bff1c7393b2bacc7c41dbdea496a16e60268d1d615f5c69f457cc7b017` |
| <a id="artifact-22d43061793ac9ad"></a>`docs/evidence/stage3/qualified.tar.gz` | 18.31 | `22d43061793ac9ad0ee43e4ab223b90e04be3dc52880b95e37ed0c4a276515d8` |
| <a id="artifact-350e73d35f6da09b"></a>`docs/evidence/stage3/reverse-release.tar.gz` | 6.22 | `350e73d35f6da09b9c920b2ad183ba524576a12723c0a9b0623aa55f49812da4` |
| <a id="artifact-0cf78a011c750bc6"></a>`docs/evidence/stage3/t12-recovery.tar.gz` | 26.17 | `0cf78a011c750bc6ad54c3b8cfa4d641ebaddbbe6800da38d21aaf5dd7d9816b` |
| <a id="artifact-1a92313e0158920e"></a>`docs/evidence/stage4/development-runs.tar.gz` | 29.26 | `1a92313e0158920eaf7a22f34ca3d2a5b14ebf2eafbec551c26e56f97ddd1af9` |
| <a id="artifact-7e2badd1371fb472"></a>`docs/evidence/stage4/pre_review.tar.gz` | 19.16 | `7e2badd1371fb472d4e8f4e8c050a1627d6586a7ceccd233300b261cb35cb640` |
| <a id="artifact-608650709d0d3ef8"></a>`docs/evidence/stage4/x500-stage4.tar.gz` | 19.15 | `608650709d0d3ef82a3a06705561eb805929a50fba639428d97847f31ee7523c` |
| <a id="artifact-ce5ee78f64fc69d0"></a>`docs/evidence/stage4_hover/development.tar.gz` | 46.98 | `ce5ee78f64fc69d055746fbf33729f7a25efc899c969dd81ac40c49cd97a8438` |
| <a id="artifact-9201bda48eb2e6d0"></a>`docs/evidence/stage4_hover/ground.tar.gz` | 4.64 | `9201bda48eb2e6d09c608adbd3beb1e4e000f503d1a3ca900619c74de0e45a0a` |
| <a id="artifact-d9c6f6ed84cd59e4"></a>`docs/evidence/stage4_hover/hover.tar.gz` | 11.67 | `d9c6f6ed84cd59e4d521707ce316861da31146923fcf651a929307fc494a6d1c` |
| <a id="artifact-cc1d6f6e94642685"></a>`docs/evidence/stage4_hover/pre_review.tar.gz` | 11.73 | `cc1d6f6e9464268570b85772f09a270f900003f415b08c9852de0a725b884a8a` |
| <a id="artifact-1ab03433b29ae408"></a>`docs/evidence/stage4_hover/reject.tar.gz` | 11.10 | `1ab03433b29ae40840e900781a6a85573de1c7f79b7bdcb2f9d1a1cff0710028` |
| <a id="artifact-4e2899f495da5437"></a>`docs/evidence/stage4_hover/timeout.tar.gz` | 10.16 | `4e2899f495da543717169dc0501334705347e2ff38f5196efef45ac905246964` |
| <a id="artifact-149e2502abaf5507"></a>`docs/evidence/stage4_hover/yaw.tar.gz` | 14.52 | `149e2502abaf5507c1519743b1c22bf0e071483a94bc2f4ea9ab897400650787` |
| <a id="artifact-fa2fec9bd19f5095"></a>`docs/evidence/stage6/development-diagnostic-1303.tar.gz` | 65.46 | `fa2fec9bd19f509588b8eefdf31eca56e7ddd329398aee912839e6748f283d02` |
| <a id="artifact-86d6a54b47a91829"></a>`docs/evidence/stage6/development-diagnostic-1304.tar.gz` | 66.05 | `86d6a54b47a91829df32fadd64f260ebe8b403d777172d48e5781be218687a09` |
| <a id="artifact-3244d6f2ccbf6612"></a>`docs/evidence/stage6/development-environment.tar.gz` | 10.43 | `3244d6f2ccbf6612a400486384db1905d92f634bb052788c4ca891fac0a272b3` |
| <a id="artifact-7f6dbb9db1613d9d"></a>`docs/evidence/stage6/diagnostic-1303.tar.gz` | 65.35 | `7f6dbb9db1613d9d7b801daecbe891819ec7abc52473a9a2f51ff4c321583268` |
| <a id="artifact-bbdbaf3b99b1fbe8"></a>`docs/evidence/stage6/diagnostic-1304.tar.gz` | 65.43 | `bbdbaf3b99b1fbe83d9528b39df0d53f7fda18de98334a9d73c200ceecfbb556` |
| <a id="artifact-391cd4e9a81d9fea"></a>`docs/evidence/stage6/formal_provenance/source.tar.gz` | 1.99 | `391cd4e9a81d9fea7153d6dadab1bd1eb4478ac46a2208346c14a83d7ca04ea2` |
| <a id="artifact-eb38fca26b06c6ef"></a>`docs/evidence/stage6/interrupted-formal.tar.gz` | 96.54 | `eb38fca26b06c6ef8895e75d250e06d034a9bcaee4f3210cb341467a8dfd39aa` |
| <a id="artifact-ecd1e496ee4181b1"></a>`docs/evidence/stage6/runtime-binaries.tar.gz` | 21.18 | `ecd1e496ee4181b19c9e0cb593bd39769dbcda8306ab6f17e83eb14f3914cded` |
| <a id="artifact-bcffbf31e493bc37"></a>`docs/evidence/stage6/source.tar.gz` | 1.99 | `bcffbf31e493bc3700b862cf924349d2b56d610b076c2246e28ac92cc909afd8` |
| <a id="artifact-83c46e24cea4e817"></a>`docs/evidence/stage6/t12.tar.gz` | 129.92 | `83c46e24cea4e817a5e1358d6143c5f8571b7b9ccf9f2086dc3f841e53914f18` |
| <a id="artifact-ebc91760c30a1547"></a>`docs/evidence/stage6/t12_models.tar.gz` | 9.02 | `ebc91760c30a154772182938ea7dc34f41bee718699a0a28f711a19205f56ee7` |
| <a id="artifact-1030beb04e744d80"></a>`docs/evidence/stage6/t13-1301.tar.gz` | 64.98 | `1030beb04e744d806102d37c91804ea33779871fd1b1e9224e8ac69aa30cf35d` |
| <a id="artifact-b4e8d87ba9fa6492"></a>`docs/evidence/stage6/t13-1302.tar.gz` | 65.11 | `b4e8d87ba9fa64923e3a159faf2b309a3a4f34e8d51fe80f2bc9eb983c940e9d` |
| <a id="artifact-b9a299429bf51ea6"></a>`docs/evidence/stage6/t13-1303.tar.gz` | 65.40 | `b9a299429bf51ea6c82138d8dbeaf585270f02b3d0140052974bd2f3f4f6fc63` |
| <a id="artifact-8e92637fb9b82a78"></a>`docs/evidence/stage6/t13-1304.tar.gz` | 65.48 | `8e92637fb9b82a78dc48bf964c1186bce69c40f47cb7099c07b522fcb0d51433` |
| <a id="artifact-570275ed2d9bc823"></a>`docs/evidence/stage6/t13-1305.tar.gz` | 65.48 | `570275ed2d9bc8230104973e2184090f720c1f79d7f38309a637d6d2a1916a26` |
| <a id="artifact-917e9949edf6b7cc"></a>`docs/evidence/stage6/t13_provenance/source.tar.gz` | 1.99 | `917e9949edf6b7cc1b9e845c9cffffa88709b74fbbae4ee5d63e49a1406115e3` |
| <a id="artifact-25620e98c88599e4"></a>`docs/evidence/t10/x500-t10.tar.gz` | 11.31 | `25620e98c88599e4c8ba98caea72c5ee519b11aefdc8652b87e53f4d8c3cbfb1` |
| <a id="artifact-7078d0b30636ff06"></a>`docs/evidence/t11/x500-t11-mass-bias.tar.gz` | 1.97 | `7078d0b30636ff065fa7aec9d3f7b387b404a14599e577bc7d33013cd0eaf778` |
| <a id="artifact-f13aef7d239c278d"></a>`docs/evidence/t11/x500-t11-nominal.tar.gz` | 5.52 | `f13aef7d239c278d39e7a8091695eb663d4424e3fed50e314ed9db00599c9e82` |
| <a id="artifact-d0d468c6377293d6"></a>`docs/evidence/t12/x500-dds.tar.gz` | 11.20 | `d0d468c6377293d692f8b9811a560469403465728243704e673ff138ae968396` |
| <a id="artifact-f4e879851495ebd5"></a>`docs/evidence/t13/x500-1301.tar.gz` | 10.10 | `f4e879851495ebd53eec9e958127d8fca2976001c1c69722f2052ad23dac7b3f` |
| <a id="artifact-9b519e603a0a49ac"></a>`docs/evidence/t13/x500-1302.tar.gz` | 10.03 | `9b519e603a0a49ac569bcb0da6f0a4ae877f500d6b46b3225cffc4561866ddcd` |
| <a id="artifact-780f35780bab9fe9"></a>`docs/evidence/t13/x500-1303.tar.gz` | 10.55 | `780f35780bab9fe99a07ae0794d4b0f460e72e2ffcf369cee494f152896f5689` |
| <a id="artifact-039ae20881db55ea"></a>`docs/evidence/t13/x500-1304.tar.gz` | 10.23 | `039ae20881db55ea0f6bf266064f0dbfec0828abec865aa7e93e3a1fcb6dfc41` |
| <a id="artifact-96185e51da9b875e"></a>`docs/evidence/t13/x500-1305.tar.gz` | 10.05 | `96185e51da9b875e52c2162ac5c941386fc2d26af9f393e1ed850cb581ef92fb` |
| <a id="artifact-1b0abe63334a768d"></a>`docs/evidence/t13/x500-fixture-pilot-1304.tar.gz` | 2.74 | `1b0abe63334a768d52443a71f34c5952ba1208226faf904524e074c9a08d6c33` |
| <a id="artifact-ab1d5e6f02613a74"></a>`docs/evidence/t13/x500-short-loss-1303.tar.gz` | 2.57 | `ab1d5e6f02613a74d3891234423eb1e6a1972f72629f9f4761ea23bd81abd69b` |
| <a id="artifact-36d92f8efd8db0d4"></a>`docs/evidence/torque_unload_20261128/flights.tar.gz` | 70.40 | `36d92f8efd8db0d4a1299b420eadab583c04c34b99d289b9ad3801a3aad5fb9f` |
| <a id="artifact-f3d1dfe626ba13d4"></a>`docs/evidence/torque_unload_20261128/runtime-binaries.tar.gz` | 24.86 | `f3d1dfe626ba13d40bbe39b2474bd3d59377b732e806582266b2e4ba5cc0d474` |
| <a id="artifact-0f212c2513de9b08"></a>`docs/evidence/torque_unload_20261128/source.tar.gz` | 0.30 | `0f212c2513de9b08a5dc75d3d25bd4cc959072b4a2c3f2940dba3937136c96cd` |
| <a id="artifact-1fe19eb72c9f9da9"></a>`docs/maintenance/cleanup_20261128/unique-log-content.tar.gz` | 250.10 | `1fe19eb72c9f9da946fdcb359beabcd6f4d555cb110e264cf76e454df4e755e2` |
