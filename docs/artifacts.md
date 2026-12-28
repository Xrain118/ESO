# 实验归档存储与恢复

## 独立离线网站

[网站入口](site/index.html) · [全部报告](site/reports.html) · [外部归档编号](site/archive.html)

下载或检出本分支后，保留整个 `docs/site/` 的目录结构，双击其中的 `index.html`。也可以把该目录单独复制到另一台电脑。浏览无需服务器、网络或原始录包。GitHub 的文件页显示源码，本地浏览器打开 HTML 才会运行检索与交互图表。

站点保留 104 个原 HTML 入口，并将 142 份文字记录、139 份精简指标转换为离线页面。另有报告总目录和归档对照表。文件浏览器保留历史清单及大小，外档编号对应页末的包名。原始数据、日志、视频和未纳入展示的文件需要另行保存。历史环境路径已简写，请勿直接执行报告内的示例命令。

可在装有 Node.js 和 `playwright-core` 的测试环境运行 `node tools/verify_offline_site.cjs <站点副本目录> <Chromium浏览器可执行文件>`。测试会断开浏览器网络并拒绝读取目录外的文件，逐页检查链接、图片、表格、脚本、索引及交互图表。只浏览网站不需要安装这些工具。

## 2026-12-28 归档与恢复

198 个逻辑包共 207 个实体文件，压缩后 30,795,216,093 字节。所有分卷均已重新拼接并逐项回读。本机保留原件，外部备份尚待确认。索引位于归档根目录的 `00_index/README.md`，其中逐包列出了原路径、文件数、字节数、提交和标签。

- [早期仿真与阶段 1–6](experiments/early.md) · [M9-C1](experiments/C1/README.md) · [M9-C2](experiments/C2/README.md) · [Mode 0 封板](m9_c2_k_m0_seal.md)
- [D0 验收](https://github.com/Xrain118/ESO/blob/m9-d0-accepted-20261227/docs/m9_d0_shadow_report.md) · [D1](m9_d1_calibration_report.md) · [D1.1](m9_d1_1_hardening_report.md) · [D2](m9_d2_sensitivity_report.md) · [D3](m9_d3_simulation_report.md) · [D4](m9_d4_acceptance_report.md) · [D4.1](https://github.com/Xrain118/ESO/blob/98ee3a7f4b07980e1956eca6a79a43a1dda90474/docs/m9_d41_report.md)
- [Dragonfly 与 Tri 后续实验](https://github.com/Xrain118/ESO/tree/e12a21637a000d1d15ce49b052bffe509ece54ea) · [本轮完整核验清单](experiments/SHA256SUMS-20261228.txt)

精简指标位于 `docs/experiments/D*/`。历史报告中的 output、原始日志、图表和离线网页链接依赖本机资料，需从对应归档恢复。D3 的探索性动态目标未通过，D4 仅通过离线工具验证，不能据此推断实机验收通过。

| 分类 | 包 | 实体文件 | 普通文件 | 链接 | 原始字节 | 压缩字节 | SHA-256 与回读 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `01_early_sim_T10_T13_Stage1_6` | 19 | 19 | 1263 | 51 | 3482081545 | 2429749863 | 通过 |
| `02_M9_C1_C2_HIL_Bench/M9-C1` | 34 | 34 | 53546 | 31 | 6426480674 | 3204073152 | 通过 |
| `02_M9_C1_C2_HIL_Bench/M9-C2` | 83 | 84 | 175286 | 48 | 6270804994 | 3492532165 | 通过 |
| `03_M9_D0_Baseline` | 1 | 1 | 11964 | 26 | 359603477 | 63700988 | 通过 |
| `04_M9_D1_to_D4_1/D1` | 1 | 1 | 2082 | 43 | 464399082 | 156858896 | 通过 |
| `04_M9_D1_to_D4_1/D1.1` | 1 | 1 | 737 | 51 | 342192405 | 129252532 | 通过 |
| `04_M9_D1_to_D4_1/D2` | 1 | 1 | 657 | 56 | 297848100 | 113427052 | 通过 |
| `04_M9_D1_to_D4_1/D3` | 1 | 2 | 4562 | 56 | 7942725550 | 3104189817 | 通过 |
| `04_M9_D1_to_D4_1/D4` | 1 | 1 | 3873 | 28 | 459320632 | 156130339 | 通过 |
| `04_M9_D1_to_D4_1/D4.1` | 1 | 1 | 12671 | 52 | 783407185 | 175562826 | 通过 |
| `05_Dragonfly_Tri/Dragonfly` | 44 | 44 | 48062 | 677 | 8453945843 | 3369541183 | 通过 |
| `05_Dragonfly_Tri/Tri` | 9 | 16 | 426105 | 4101 | 22999847100 | 14166493412 | 通过 |
| `99_misc_unclassified` | 2 | 2 | 18 | 0 | 255300078 | 233703868 | 通过 |
| 合计 | 198 | 207 | 740826 | 5220 | 58537956665 | 30795216093 | 通过 |

在 Linux 归档根目录核验。原始包从文件系统根目录起保留相对路径，建议在独立空目录恢复。分卷按编号顺序拼接后再解压。旧的 2026-11-30 清单和恢复方式保留在下文。

```
cd /home/ubuntu/ESO_Experiment_Archive_20261228
sha256sum -c 00_index/SHA256SUMS.txt
```

<details>
<summary>展开 SHA-256 清单（含索引文件、压缩包和全部分卷）</summary>

```
201e53c6d6d81fe44100ddd1feb1007a326ae5c85b7ae01f9b7912d5be7343f7  00_index/README.md
d2534e33d2df7664353a8476c9078b931941fcd492cf9101841e6b99fc908808  00_index/cleanup-files.json
f483eb88345b99d0073b5379bbc551c983f58390b51c0cad096249bac60c1f87  00_index/cleanup.py
c91424c90d5e77e54eec73925e10a4b8d3e82553e9d420793858946629739260  00_index/inventory.csv
975c65d60ca3aba88b027dee623396aca29e1d925e19d5028d91a5a6d421b9e8  00_index/members.jsonl.gz
ffbecd773489c4faab2609bf1a71fab14e88c3de8f1499f03395a54950b81f03  00_index/packages.json
c6a805e3b890cadc515c9859ae46e6fddb0e96c0a655fa4dc0e2570cfdb0e609  00_index/paths.md
3b1d4b604971cee652958561080b1b434eec23b226e6f5ce502c9007a60faf62  00_index/source-tree.txt.gz
e7295fb51de4ecd75149d220e4744fdbb85ee1ac56b52f5576e06c5006b71839  00_index/sources.csv
c23454e543b90d25fd111627035ba651643bf7dc8b53057e798b282ad7ea9001  00_index/statistics.csv
d818cd704787fd168c38a57eff7e76d0f0e9c87c9091aa59f61ad4195eab9750  00_index/tree.txt
c5b1db634ca84602211327255306e1108820b9ee1065ca8beca19cce424a8d7e  01_early_sim_T10_T13_Stage1_6/2026-09-24-PX4-ULog.tar.gz
34b3c76a224d5a2fff4fc7bb499e3d31f42865f3d4f04ed919091ab1c6c979c5  01_early_sim_T10_T13_Stage1_6/2026-11-26-PX4-ULog.tar.gz
cf51571f392936c1b301a8fb7d4c46dc983839e762dbd81b1e422aadc53fcc66  01_early_sim_T10_T13_Stage1_6/20261128-worktree-g5_v2_20261128.tar.gz
ecc6b829610fbc9276caa211759c9e661376fc31ce3f9761b70bfb2639437232  01_early_sim_T10_T13_Stage1_6/20261128-worktree-g5_v2_preflight.tar.gz
22aac0aed5ad4c895ce1d17112aa3eafb0137c3c264e7530687819008423034d  01_early_sim_T10_T13_Stage1_6/20261128-worktree-torque_unload.tar.gz
116cde412d8633b15cfbbce7139b80eafcf07cd38360b6fe6497cb7a6507e119  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-g5_v2_20261128.tar.gz
83f9710601873464a16db30bbf2342fa63f59e4b3d73f18b7923c17ee2e33fce  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-stage2.tar.gz
cc0b48d8dac480a824940aa52afd3535475d7873610c82b1b74c31bdfcb463bd  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-stage3.tar.gz
1c4a723417d5e1425fe73a985de53fa9b9db25fcfd73def4d743ed149074654e  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-stage4.tar.gz
f7515d95060ad99fe5bea3426ee5690bbd606ff65479c918e3ad782903c0f5dc  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-stage4_hover.tar.gz
0e4311ad32f64da08c2d91cb753281d04a58a5c5984302bad5f1f928d8a30e22  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-stage6.tar.gz
55008c427e1a007d9703d7cb9e8dad1a15e4ff649dd532b996bcb17e6020860e  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-t10.tar.gz
8cf0170dfcce801be30d29b18128c2355baf162e97c2eb2afc99f951e046c8fa  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-t11.tar.gz
1e3d3825674e99ac97088b11859febe7ab6c33b8b8da628c102a18baf861148f  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-t12.tar.gz
36b649e3dae92a231c9ae0a1062fbf5f1cced9ee718c7ea5e341ce5037a61ea1  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-t13.tar.gz
677d6ab6c8931b94e3e087b21a28c78a61a34c15360d8831279d382ca959ffa8  01_early_sim_T10_T13_Stage1_6/20261130-acceptance-torque_unload_20261128.tar.gz
0c569fc13d8ca2f0bc72afd1f53bb0af8f14e4d0a28ac5aea01d17f62ae14775  01_early_sim_T10_T13_Stage1_6/20261130-recovery.tar.gz
72c5f6ed744f7b3f22242157c74e56161444fd300f3306d0f838a8fb2c823f98  01_early_sim_T10_T13_Stage1_6/20261223-recovery-275.tar.gz
b8b2dbd46bdd3e9f2c0c6a785e555ba86415ac0436699cf7bdd9959df8c9cc4b  01_early_sim_T10_T13_Stage1_6/20261226-review-G5-x500-1303.tar.gz
a18d53c906fe6ff4b4b18c7852800ddcbc2b7031f7cf47833c61c9ea66408046  02_M9_C1_C2_HIL_Bench/M9-C1/20261130-QGC-telemetry.tar.gz
30f22b7aa50598f8fdc5ef5fdf6b8b74c1300d3288bb3588deed5efbd9d2390f  02_M9_C1_C2_HIL_Bench/M9-C1/20261216-C1-A-local.tar.gz
7d9676771e87c4a1864008e4ccfba4da73dc24b8357c36762e24c38daddefe59  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-2026-11-30.tar.gz
3e222d532e191b7de07818c893c7a74fce660bf5374ab15ac7d32d6f12529cdd  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-ESO-B5-G-20261223.tar.gz
f7d9a7670bf2d84ad5568d2c91f633b2cd545a5fd4c82ea25bb71c578f1d3a8d  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-ESO-B5-H-20261223.tar.gz
4cff38fc32a05d7be8b5666219acdbcc14fca0b8ec1b453cf3e2eb02294fa4df  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-ESO-B5-I-20261223.tar.gz
ac94318a1d25b7c683b17ff37cd46cbea359a5c743ebc3c1b0e1846f986fb6b1  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-b1-native-20261216-2001.tar.gz
d7faf4b83049fd67db45b448a8e3eb3d2153d41727b4b4589e586843ca3691a9  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-a-20261213.tar.gz
ddcdb60ea9016d24a21a43746d9195f5e1f3024efb8ba6c325492dd36464d071  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b-20261222.tar.gz
d60a5c7d4bcc906b13f1d56bef8806c3ce6254deefdbe116cefee45dba166785  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b-readonly-20261222-173548.tar.gz
de83335ded7af94ca121ace5436875bdc87ab58b813416ca99143be8acd06e45  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b1-20261216-1956.tar.gz
417ec0b4ffa8d04e2ddbab9a7b2af3d41e8abf75178572409ac45b1f2f093946  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b2-20261222-184709.tar.gz
ab037a4b480ff08e8da6e26e79de1b2fbf1d7aacdde8ef45c63dbfc9aad246ea  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b3-20261222-185114.tar.gz
6950eaae0d33d54eeb0489312e71b82753eb0c0595a09406666315f75211bc1f  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b4-20261222-185723.tar.gz
abebfb1f0cbeca842f9fdfb38e1298472a39d6b512bf5f363d5471dbcf90dfd5  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5a-20261222-190720.tar.gz
d4e8da9ac19c1ab490909a10148a0ec5ae38b49fd6e10e3a8206ffd7f36f84ff  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5b-20261222-192232.tar.gz
e068af1ee8b99839eebf6bd7518d8fb1669b2fcd27781c3d238345a843705fc1  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5c-20261222-195219.tar.gz
5cadad1776ac21d541d6c8af069bae489d70af29a8b267001265740721443edd  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5d-20261222-201024.tar.gz
2dc7d2c18dbe1b5ad304c70ad5f43878e5e200c66d5fa118c42904e969246d71  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5e-20261222-203445.tar.gz
2bd6faf8d9ae1eb3dacb6b30f05e32879cfabf23615c8f9645e7d0d1f1b22b96  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5f-20261222-205904.tar.gz
c3e0447c7cf9d7f77f46ca7a140c4e9ccd0c8cbf0e53db010a5f3f18fdf14eed  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5g-20261223-115627.tar.gz
8f68263dd10a3428aee92c85bf3387f1a3392271137e5738c8476162a45dd19b  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5g-offline-20261222.tar.gz
98008e5f27454abe64b33e36b21d1309bbbb8844c85a9f53c219a1c0eeefb628  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5h-20261223-125244.tar.gz
7085cc146fa7a940244cc865deb28b81e5982c2337def5ae1d7838ea9e251027  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-b5i-20261223-134545.tar.gz
a2055f216f6f04dee9871d57f98fd4e592965afdaa1e87bfbd3e71877ddd7196  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-dds-build-20261216.tar.gz
e3a02cdbce91242a1fed6defc5d46373a65f415b5210a03bdb3af49e2badfcda  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-c1-dds-regression-20261216-2028.tar.gz
df4848ad05adba9862e3f9afedaff56cab39c791d074c625e0322d4fbf3ebb71  02_M9_C1_C2_HIL_Bench/M9-C1/WSL-m9-lubancat-check-20261222.tar.gz
235fc24cd8c84f790fe463b2acdd3147ac447a06dcad905ba0e614cc6c5cdf8f  02_M9_C1_C2_HIL_Bench/M9-C1/Win-20261223-Previews.tar.gz
c89924c19e1da4b8bbb816dc5ed45980c5e68e4fe9b60cbd5b87b6c47dd6ed62  02_M9_C1_C2_HIL_Bench/M9-C1/Win-CUAV-V6X-DDS-HIL-20261216.tar.gz
4dc43151ffb75239ab8b5fc7dd9adad0996d1c07f3c3b8a1b9e00ad4fd64dece  02_M9_C1_C2_HIL_Bench/M9-C1/Win-ESO-B5-G-20261223.tar.gz
043121625a7f787aff51128b5c1b8341c477db2e24c04c68b889d9a3c2d0fe8d  02_M9_C1_C2_HIL_Bench/M9-C1/Win-ESO-B5-H-20261223.tar.gz
195f766067d160d954cf4403c416a46a885a6f2a7bc97ce0054808f83c43e4df  02_M9_C1_C2_HIL_Bench/M9-C1/Win-ESO-B5-I-20261223.tar.gz
56923886080aabe72e18855d07391f8c5cf5f05b7dd960a01f81582cc539a9ba  02_M9_C1_C2_HIL_Bench/M9-C1/Win-PX4-v1.18-HIL-20261130.tar.gz
d966ffb50f157e79b0181991b07121c1b4d001e8f12794be98117339c58f7714  02_M9_C1_C2_HIL_Bench/M9-C1/Win-m9-c1-b5i-20261223-134545.tar.gz
2920a81b6795d9602c6ba2ec24f5aff3b3cc3a7c1bbe725a630437e62b0ac39a  02_M9_C1_C2_HIL_Bench/M9-C2/20261226-review-M9-C2-K-DDS.tar.gz
51f04b6b2e84419d6cfca7731e4a6b114699425df9cdb3407b2d978374977e99  02_M9_C1_C2_HIL_Bench/M9-C2/20261226-review-M9-C2-K-UBOOT.tar.gz
ebe4e479bc0982ca5f6e4657c67721f40dc12ca6531f07092b1bda4a2bde631b  02_M9_C1_C2_HIL_Bench/M9-C2/20261227-M0-index.tar.gz
6997c2e2d8a9ab8a84a3acaa684f8cb8c966d93392eeb9d1ed6c7e4070688e8d  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-.build-m9-c2-k-baud-aba-20261225-1301.tar.gz
c2dcca59791d91e1b888c11b3140c46dcc676d08f475a9a7463b9559e58b8446  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-.work-usb-ttl-offline-20261226-1217.tar.gz
061abbfc12e0b5e8f7281e008703630ae400c6350f4eb1b73b90faa6149289af  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M0-M9-C2-20261227.tar.gz
1ff0216e63e6c8a0d5741c9a566d9f0cbf3687d194a1a8552950576ac78fa0d2  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-A-20261223-152746.tar.gz
fbb08428c938b3458bc4b9ff36e0b727aaf0e99a21922ff7674332deeea4f2a5  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-B-20261223-154148.tar.gz
3a5124bcd41378fc0392bb34666463af6d5d02ab96dedd671f6263eccb443b59  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-C-20261223-155756.tar.gz
935c53c96e543e1e7e33443977dfc67d63175e8d68de60a3d54e441e9216c45f  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-D-20261223-163100.tar.gz
f23925523dba047525b80403310dc30666edb83e02a7ab7e077bb96fb9db97fa  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-E-20261223-165500.tar.gz
458d88b35f18f8a026f20522e20115f50e11f96e13c4538980743c7cc7ce2e75  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-F-20261223-174215.tar.gz
974f59d35aa5a6103964dcf3ada5daf0cc0ac1c433cb02b7fb585c89f78e0352  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-G-20261223-181846.tar.gz
5cdda26cd3571f69e5ed3e130df1400fec7bd094fc53ffce3e93af509b1e20d4  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-H-20261223-195320.tar.gz
cc313f0536022c88b0d31b7c9f37f123f1fb412008a8dd9b4b72710201830303  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-I-20261223-211300.tar.gz
4711f93176cb8868d6b38f92defc6478671514c72e2870447c1dd4610d76d3d5  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-J-20261224.tar.gz
b511250da5ca890bf874e24fa77b388c2619120292469ddb3c58d92c186150ab  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-1500-quiet-20261225-1402.tar.gz
b7f324c9598ffad5041ab330d26257b2080e2b976dc9074116586d72ae83788b  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-20261224-1955.tar.gz
345e4b94d44ae0a517d8c272613bc7f48681cb039c9baa05104e682b048719b1  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-M0-20261227-1026.tar.gz
ddd831df0d13ed80a52278724646419d8b860920f682fe7cf4327c5d4beb244f  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-M0-SEAL-20261227-1206.tar.gz
fc975aa8f06c550e1af2fb52b79bbcf65616229ee131ca2222a2afcf662b1d94  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-TIMESYNC-V6X-20261226-1422.tar.gz
d99ea16d3241ec54c162b674a3fab8735935a48a10d15033516cb47bb901dadc  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UART0-DMA-1500-QUIET-20261225-2102.tar.gz
c096490b55691ee133e7cc59ca201235ea29b17d29a57197dc288028980fe055  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UART0-DMA-1500-STEADY-20261226-1044.tar.gz
205b28a2780f4f2b40985797f061ca726df33cf668daa0882921ea62e7eedd16  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UART0-DMA-QUIET-20261225-2005.tar.gz
fef66409e62642b6fa79e3b49366a3f13780ccc207799d5c9d7e126815eb6b4f  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UART0-DMA-RO-20261225-1451.tar.gz
efe70c789b64d6a54c4715e0e5ea79eb3a107eb2e378e394c8f64a8d3097b64a  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UART0-DTBO-HOST-20261225-1556.tar.gz
b70f3b999e774d8f697fcb42fff6659ab23efe1d088fa13a4e2b483462f812f1  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UART0-RAM-20261225-1916.tar.gz
4c52a5f5fd2f8ae9304a1728949dd8f272cd6d4d6a02b8b88d6f75fbc155b903  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UBOOT-RECHECK-20261225-1832.tar.gz
be2a480e900a9f554e382f85021bc29919e83edd12fdd0ed81bef7fb0ae2b14b  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-UBOOT-RO-20261225-1623.tar.gz
290bbd207e649930d081e49c46857d368c0b53a9bd6f9aed9afc8a88c7ba5605  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-USB-TTL-OFFLINE-20261226-1217.tar.gz
43c0536f2fe5544994177a1642524e7137fcf61251fb4503a213b91fc5fb4e6f  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-bandwidth-20261225-1140.tar.gz
cac79c9f090cb2dea2aefc60db6a02f42cca1c6176075ff707916665578c03c2  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-baud-aba-20261225-1301.tar.gz
d8a99eadd7b0424a289f0ce78f759f3c8b83b2181c968947c05f2dbc0bf40acd  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-baud-preflight-20261225-1241.tar.gz
ba1223faa7458f0374b47de9e0eef6a93813d2047902e848f3ca25158c68b4af  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-boot-20261225-1051.tar.gz
215849ca3a55c78f8b9842fd1e32e56004af37ae0de509ac552fa1cfb5e6194c  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-link-20261224-2123.tar.gz
f528fa7ae5f0c821a30f669d92b7705294ed7ebe896e925602e083abd9899344  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-offline-20261224-2042.tar.gz
9d6638d78cb60278bb701433356a6681e4bf4018d67d139bf65bb65c4024e52c  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-M9-C2-K-wire-20261225-1110.tar.gz
c0d118167c51b56256cc32116058951e393ec7e7b72b9a42d9547a7e978dac2c  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-ESO-Recovery-V6X-20261226.tar.gz
ff93981dd8ccce5101a7666a30c0af4962178b4b3bc926ecdd686013746c8863  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-M9-C2-K-Timesync-Design-20261226-1408.tar.gz
cbeb83d5eff1a8166b36bf1054adcca2e38889be88f4dcf5492aac547efd9e67  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-a-20261223-152746.tar.gz
93890b3bb92587b234d3b184d8171bf8a63440c840a7dfcf88b39715192d6432  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-b-20261223-154148.tar.gz
e270871783f8e3d78269e39e833aa3e462207823feb1530306fc5f2f31e51007  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-c-20261223-155756.tar.gz
61f082f14f9a7d4bb861e414291627c0eb7e5a9fc637142ee7291677615d466b  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-d-20261223-163100.tar.gz
182fa36f3bac85b45f6a592647745377a44b08ebf85944c15fc3e0cd69d908c3  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-e-20261223-165500.tar.gz
bba011a660fd761894c6b6d17ab6bf0afc6ae14779a8ad829714fc824fb6ae29  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-f-20261223-171000.tar.gz
10fb243a2c5033ef385175e35ab5b8d274c87cedcaaf03c059365e287a1ad1d0  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-g-20261223-181200.tar.gz
6fbdd018099e2ab54647a9a4f2a4b416af3fae1ab63d3c6b600bd68885d37351  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-h-20261223-195320.tar.gz
ff7a6dabe28d9783d4816279ed7021c8a9ec1cebe6fa8cbd6f9cdf2d88bf18af  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-i-20261223-211300.tar.gz
5a235a6480435a8325a4648b8c9f924786d4e53faf1ad38786eb4d77388e4d62  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-j-20261224.tar.gz
312db9fe422f6b5b4375efcc4e6455aec1e53db75b1d0da3ed7af2ebea51f770  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-1500-quiet-20261225-1402.tar.gz
49b1dab5489affc621d5888c0f5036ece4d951dda7970d9c21a8c70061ce42f8  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-20261224-1955.tar.gz
2bda745116a5af6ef45f6a2a072e7c44837366bbb10ecdd872a2bc03acd5bc6b  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-bandwidth-20261225-1140.tar.gz
dcdef20354005ffa02c26e9106c420b40d298fc10302565e60de68157d920079  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-baud-aba-20261225-1301.tar.gz
8e05586d6a81c50eb061a0d82f1ea26bb55869068681c0350be63ef7a0011a96  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-baud-preflight-20261225-1241.tar.gz
d83ff853a5970f6200f72eda7e4411bb25d9b286f4ccf254a1bc88ca31954f5a  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-boot-20261225-1051.tar.gz
0f53fb7d44ef4498214e80b0a924345b55652d5417533dc32b1f7ad2514720c7  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-clock-diagnosis-20261226-1326.tar.gz
4b8f96c0b5f0241da79b7788161655c034b9666678aa06fb98f9ecb2f7ae52a7  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-link-20261224-2123.tar.gz
c2711cf27201986a3f344d410c50a7c8a465bc2e831820f37c1f0e5f9c408b01  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-m0-20261227-1026.tar.gz
d27837f9f5607dc59da96f0d075801098abf9afb01e4f9e2b93e3b02157ec7b0  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-m0-seal-20261227-1206.tar.gz
c32c508b0de5ebd7f096e6371871d06f176ead9c4c1ed9f8164b2155817eb6aa  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-offline-20261224-2042.tar.gz
0cc8ba1b0dfe62fbacdff6cd4a2bf647e87dc6471d219a13a379601276057e46  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-timesync-v6x-20261226-1422.tar.gz.part001
69d93fb3b525d2a061d4dea14e3d030442680ff98df58acfe56f1e5cbf73c456  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-timesync-v6x-20261226-1422.tar.gz.part002
094efb6e74a6a53e20b904680cb6189fd12368aa835b9e3555fd109b356eea35  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uart0-dma-1500-quiet-20261225-2102.tar.gz
76e27c9461c1e7c03fd629509bc330bf905ba2f08af2cf2fd4f0fae0ad06f8c4  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uart0-dma-1500-steady-20261226-1044.tar.gz
01d2ecb07586f854730ccbed9346221c5f32d9797a5ec6c950a5a0610cb62fbb  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uart0-dma-quiet-20261225-2005.tar.gz
b3c40b07503c1e44e26e4d0a923706ec0e0dbd8b98db6fea028c65999aba8eeb  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uart0-dma-ro-20261225-1451.tar.gz
c5fc499dd992fa50059908ac5f0aa00c3ed866a7379fa4c22fb53009ef05b386  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uart0-dtbo-host-20261225-1556.tar.gz
8d15a0150642332b2cd5ac317f66bd6549103cf91557195201eb8af7dc12cc07  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uart0-ram-20261225-1916.tar.gz
f8e18c7b335802156dcd1e6ea7c525458216eab44bf1bdff0190e76e138c8412  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uboot-recheck-20261225-1832.tar.gz
a739c173f6303ffcaf1ec21f670931487a5203082f9fb65fd2a3d13f5be7b250  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-uboot-ro-20261225-1623.tar.gz
140c433a19f4e7531a769661d2354f5483089e07ea57dfed2237ec6391521326  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-usb-ttl-offline-20261226-1217.tar.gz
6be9e6bbe2654a668e565110c3861eb1a127ca7cd3902626cf705f913eff5266  02_M9_C1_C2_HIL_Bench/M9-C2/WSL-m9-c2-k-wire-20261225-1110.tar.gz
1f8df5442259937888af00869a5a421f64da3d5eaff9f0f6a43fcfb76a5d7a81  02_M9_C1_C2_HIL_Bench/M9-C2/Win-20261223-ESO-C2-handheld-guide.tar.gz
837094d6448e77d2c220c0ae1898b9a5e44dd7b417223f1503d35f8524a23184  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-A-20261223-152746.tar.gz
92c02550e291d2ca0125db66c9ca53b02f67d8d92a81140f1ea7324b0b4f1b78  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-B-20261223-154148.tar.gz
8be9780c5918d8c097a6b46d90c4c9967c1f9d2b25bb062ac3cd4803cd80e5a5  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-C-20261223-155756.tar.gz
06e58228dfd25d3d54adea95985cb98b2047b2f11c6ec5697123896ee0dc5cae  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-D-20261223-163100.tar.gz
2cb0cf5e303daa3d43d7e1ebdc07206aaa76a0d57ca398842f77f989ff3fd68a  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-E-20261223-165500.tar.gz
5b98b5dcf1550dc28c17735a334b1a3b69c05ec39fc8e5c34ef1c69f2458d1fa  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-F-20261223-174215.tar.gz
ab5bf5fad697e854ee940161d469dd68099eb7f0c99bbb5fc4512098b88c1b3b  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-G-20261223-181846.tar.gz
2e41ad6216d03ec786f3819f0f398a8f3912c3457e40b1f72a2003473440b4c7  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-H-20261223-195320.tar.gz
1cfaf6c91cd0f0efbd95a2c4815d0048afbb6625452262e69e8d1b2af081dd34  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-I-20261223-211300.tar.gz
62b09b0a801f22c3293fbfadbca0fa53897eb4464a59b13c0780c3e1cfb471d0  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-J-20261224.tar.gz
adc1495e606e67ac15872983cbee04556582399fb4f70a4b1c16732bed7ab621  02_M9_C1_C2_HIL_Bench/M9-C2/Win-ESO-M9-C2-K-plan-20261224.tar.gz
f425071eee2cd9ea141ec7516c79baa0c5921bc3b873c5a7f96a9f667dfccdf8  03_M9_D0_Baseline/20261227-D0-final-and-trials.tar.gz
4338b2b2f4adc72ff0c83cc1f11937a994d1ba51cfa55d3486e17b3278ee1692  04_M9_D1_to_D4_1/D1.1/20261227-M9-D1.1-delivery-all-runs.tar.gz
32a1485b17be23153c0e1773e8d64722cb09cac78ee49451e6e13db5868dff88  04_M9_D1_to_D4_1/D1/20261227-M9-D1-delivery-all-runs.tar.gz
c335ba39b75763dc1bf7339267b02cc92b0cc601d900554d485847c04a3dd847  04_M9_D1_to_D4_1/D2/20261227-M9-D2-delivery-all-runs.tar.gz
6628b0df75a3e89cb32a2b04d0d882b6cbbd26c3b8f949e01c8fb78ffcff19e7  04_M9_D1_to_D4_1/D3/20261227-M9-D3-series01-all-runs.tar.gz.part001
e0ccac707cc596c7ed5e9012d84413274c84489f5a1087006db4c1b70bfad730  04_M9_D1_to_D4_1/D3/20261227-M9-D3-series01-all-runs.tar.gz.part002
a401e81e3dd86fd76baa18ef724207bf2d91b69754e7d87031f560c0fb8f82fc  04_M9_D1_to_D4_1/D4.1/20261227-D4.1-trace-and-control.tar.gz
69b74cd4e13ccca0fea23e6f7da9622844b7df5332b65fb751f0568eccc0a6fd  04_M9_D1_to_D4_1/D4/20261227-M9-D4-offline-v1-all-runs.tar.gz
bc48736b19796ab3e48548fc82f9a356c8fa4bb8039a3a7171cf018a29b262af  05_Dragonfly_Tri/Dragonfly/20260930-flight_20260930_210903.tar.gz
ec701cd49ed539c0ab90139628f129ef8f2543993514b9759c26b27638a32b67  05_Dragonfly_Tri/Dragonfly/20260930-flight_20260930_212614.tar.gz
68a89328a4d59a802e04d0b2c112c620278097fb8646a185ca1fd501eaf27c0a  05_Dragonfly_Tri/Dragonfly/20260930-flight_20260930_212715.tar.gz
49815d56dace765327109a2e00d66f314e322c67569c0e7ac67debc369aee8c4  05_Dragonfly_Tri/Dragonfly/20260930-flight_20260930_221237.tar.gz
a32aa57fc9c7a478e55529a66317846381aeb788a6702656d917acbd085e4208  05_Dragonfly_Tri/Dragonfly/20261009-drawing_model_20261009.tar.gz
aceecb0f1e6ec27efdb07df7fb923ff69575dc31ed5a94352676e9d46d758ada  05_Dragonfly_Tri/Dragonfly/20261009-drawing_native_acceptance_20261009_1.tar.gz
52f45859f53ae0061f25fe1122d5bee4d529105a79b36d7fc36690019b17c3b8  05_Dragonfly_Tri/Dragonfly/20261009-drawing_native_acceptance_20261009_2.tar.gz
fc5a3b67ecb23129a97ddd17083c8337c3d2a95282572f19d845f08018763fdf  05_Dragonfly_Tri/Dragonfly/20261009-drawing_native_acceptance_20261009_3.tar.gz
a5408bb42b950a9874ea10a0df1c8a31a927bc85e9604c86d92350b15c4b3448  05_Dragonfly_Tri/Dragonfly/20261009-drawing_preview_20261009.tar.gz
41ff816bfd9373beb7f59e7b9d8540186992f3df9a0f93e53d35739b12c7e586  05_Dragonfly_Tri/Dragonfly/20261226-ESO-build-tests.tar.gz
746570792c0124159e0c94480fc863ca1fc18c142fa5acce46c77036bec55b6e  05_Dragonfly_Tri/Dragonfly/20261226-roll300-build.tar.gz
a7ca22ddcf9085f75681cebd37050e59a2659ce8da725ffc991adcad0b20355f  05_Dragonfly_Tri/Dragonfly/20261226-roll300-probe-build.tar.gz
f446060c18043fb99e00ea61968c94e21eaf639a03d94751f5c5bff47d8e7f81  05_Dragonfly_Tri/Dragonfly/20261226-roll300-probe-rebuild.tar.gz
65ad8f520bc4f7c4efee8416e6f5b1127f962b776cbf9547235fe220641d37e8  05_Dragonfly_Tri/Dragonfly/20261226-roll300-probe-test.tar.gz
c0b319b9ec89a312ec537601a0b0cbcfb1648c5ff4fbac0b08afc4ffbcd0a138  05_Dragonfly_Tri/Dragonfly/20261226-roll300-probe-test2.tar.gz
2359f5569b96cc9d4b9ca1ed8ed482805e3c9e79f18dbaab324962f335267d1d  05_Dragonfly_Tri/Dragonfly/20261226-roll300-shadow-build.tar.gz
85e6bce888fe334a042eb78b346f5b489e31112ca06c4d852c9806e72b1e1b7d  05_Dragonfly_Tri/Dragonfly/20261226-roll300-shadow-test.tar.gz
09675804be035bd83008f5530da3a4e322ced29956821039a0fa9552c29fc0b2  05_Dragonfly_Tri/Dragonfly/20261226-roll300.tar.gz
96680b19909c296ceca1534d098e1b798448d37153ed731cc0cd89f27672d57a  05_Dragonfly_Tri/Dragonfly/20261226-roll300_20261226_121522.tar.gz
929171002b2a1b9ddccaa2df0b5e5d68709a8fb80f47d18ac0275e4646a3d71e  05_Dragonfly_Tri/Dragonfly/20261226-roll300_20261226_121623.tar.gz
3809f7ceb21bc0721882c12c28e5abd1fda310af94c556d63a3e085347cc1521  05_Dragonfly_Tri/Dragonfly/20261226-roll300_gui_a.tar.gz
fdca475cbac2f1e72c472693e9ef96d425e5e27ec3c3cf5b377e166d14fbfe87  05_Dragonfly_Tri/Dragonfly/20261226-roll300_gui_b.tar.gz
61d8cee7c114c3fa5f4089d264193ecb4df130298fff9bd01e6a0628058cb504  05_Dragonfly_Tri/Dragonfly/20261226-roll300_probe_negative_01.tar.gz
57e335dceb5f5e9b381b765132cb84b8921a7e173273f0a44207f56706282598  05_Dragonfly_Tri/Dragonfly/20261226-roll300_probe_positive_01.tar.gz
5452d0d5215df753666fa24b24e6e465c3afcc4f286fbbc0f21f4212d4028657  05_Dragonfly_Tri/Dragonfly/20261226-roll300_probe_positive_02.tar.gz
3e589e2c2903daf27338034fb4224dbba5b64d6dec7b6a9b17dd84853a553d09  05_Dragonfly_Tri/Dragonfly/20261226-roll300_probe_reference_01.tar.gz
1be98404e53f77d92453573d255e9b7a5209fe9a6839c90d55ec260a786e35e6  05_Dragonfly_Tri/Dragonfly/20261226-roll300_probe_reference_02.tar.gz
e4de032668d64baf0496676cb8d144084973b196e476a9f346e74143062bacb8  05_Dragonfly_Tri/Dragonfly/20261226-roll300_shadow_01.tar.gz
54cfa500e9a103cf9885e1dafb58dba3404a6e874b6a546c1ea50820b8b24846  05_Dragonfly_Tri/Dragonfly/20261226-roll300_shadow_02.tar.gz
333ff1c9b79cb880ea940cf8c8ba04e6c0bfeac785979a2ca4b325dc1f6d1c18  05_Dragonfly_Tri/Dragonfly/20261226-roll300_shadow_03.tar.gz
64736af072c5b0aa145ea56c0eae90bb1622030beb97387da1e4675e8d26ef66  05_Dragonfly_Tri/Dragonfly/20261226-roll300_t01.tar.gz
441a1bcc5a3697bc917689c6a52fbc49d10f9b73dde1b4cadee15274ced275c9  05_Dragonfly_Tri/Dragonfly/20261226-roll300_t02.tar.gz
09e33cbad7e7a31d82d783a6fd8f0cdf4a37b07ff750234c5b3c3c9f9a7b3176  05_Dragonfly_Tri/Dragonfly/20261226-roll300_t03.tar.gz
beb9991072f27476ce3286a76794c18decde979b85d6bd8c61e54179d4ce3323  05_Dragonfly_Tri/Dragonfly/20261226-roll300_t04.tar.gz
4f168b04677279dd439c4822dc08fb6e2b9ed308561d77e4536afb59e54917ea  05_Dragonfly_Tri/Dragonfly/20261226-roll300_t05.tar.gz
540faab668fb66cae056b45946486e4212672eac60277190d8dbc154f8cf9a5e  05_Dragonfly_Tri/Dragonfly/20261226-roll300_t06.tar.gz
4da9d52763b97b54eede2396c682d6095664ef498a18341bee969b48bc81471b  05_Dragonfly_Tri/Dragonfly/20261228-Win-Dragonfly.tar.gz
9ad4f4df2f53934cb5d7ebb70561afa039e83e351a3bf52fb10a0662b930dfcd  05_Dragonfly_Tri/Dragonfly/20261228-Win-Gazebo-takeoff.tar.gz
8018654730f1f98b19ac450c078414b6bf239d5ca26e86187d8eabde5a6bafe2  05_Dragonfly_Tri/Dragonfly/20261228-snapshot-native_acceptance_1.tar.gz
5c668d35dc413351b42b09f36d351aafe90428ee6fc4c82a249b1cddc375316b  05_Dragonfly_Tri/Dragonfly/20261228-snapshot-native_acceptance_2.tar.gz
8d91b6f9eee881ead432c4f576aa5b58b68a5b6702ed8aa12e462aa2ca50f462  05_Dragonfly_Tri/Dragonfly/20261228-snapshot-native_acceptance_3.tar.gz
1eeae69a4a4bfb0a71e4624ff8e700e6e7fa36968a909616ca96b7fc9d36556c  05_Dragonfly_Tri/Dragonfly/20261228-snapshot-native_hover_1.tar.gz
2e641a28bfbf09ee9e26bb4dfae39faf05cc59a4fb42d104d4fca6b21b4c298f  05_Dragonfly_Tri/Dragonfly/20261228-snapshot-startup_fix_validation.tar.gz
554538bb034d2bae5600eb95ecdb4ce42ac345c833a13bd6f5ccf6c42ca940ed  05_Dragonfly_Tri/Dragonfly/basic_takeoff_land_20261206_c8e07d.tar.gz
4c953c470a6b607cd3f46997b283b146cf8d631d2f459ee3833e98424564fd27  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part001
7c8800784033d2438274af7691118cf2f722b00741ef187361f4d715a3fe15ac  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part002
7eb4f673d8d6591e651ac4318c7a07ef0043ecb98d0a0c31567823c0d9328b37  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part003
18d4b69c022a0a331f3f80e15dee207c9b62460e4a3ecbb843415496fb9ec8ed  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part004
7909674397941df5a2ee9298b490ce1b38aeeb8c56c1fca11892ca2b953a9eb6  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part005
dac3cdb1ae387177a06722dea02fb20b571555a3920a17d6e006262e59efdc76  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part006
47bbb5ddf0e9a4c07887c39beb5d599721d87250781a2e8ce0d524963ee369e8  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part007
ed888047e190e6c10730b5050374d53db59e68165c339d9843539e3f241d28f6  05_Dragonfly_Tri/Tri/tri-m0-20261227T133356Z-zRUHff.tar.gz.part008
4f75688c6b00de8058699fb9574e0fc93b5d67714d517083c2049cb29f264a23  05_Dragonfly_Tri/Tri/tri-m1-20261228-recheck-4dJUW628.tar.gz
aaaa509722a498b69576f6de42e35b0598db1e913f1c386ada3bb45eba76dbc2  05_Dragonfly_Tri/Tri/tri-m1-20261228T031917Z-CvIm45.tar.gz
cd0482823274874add5b5cb90b486dd10b0bc51e3ef5947658acd09a602d1511  05_Dragonfly_Tri/Tri/tri-m2-20261228-repeat-rMnrhr5l.tar.gz
9843f63c406b7139dad8cabfc190fcbc240292e87595573e49378701b97379d6  05_Dragonfly_Tri/Tri/tri-m2-20261228T035042Z-9ey4Iw.tar.gz
4649d4e09670478f356447eaa1ba1782364ba35586d806c58a0dbb83ea335160  05_Dragonfly_Tri/Tri/tri-m3-20261228-repeat-z8YDVdG8.tar.gz
5f1cc3a5127aa9a79dc01a6db486898830e1d046b0d8e9324a22c939f1834c7d  05_Dragonfly_Tri/Tri/tri-m3-20261228T040455Z-NRjTzb.tar.gz
c3d3e34367adc2d61ad7a5725a592efa67d35633bb70b01f1d181309eef3883c  05_Dragonfly_Tri/Tri/tri-m4-20261228-repeat-ivR04nxA.tar.gz
71a0141e1db7ce8c996af7a9fa485b00df82a064a3d40199be6d5073add2b17a  05_Dragonfly_Tri/Tri/tri-m4-20261228T044606Z-yHxOoN.tar.gz
a845f41ce4e542b0a6eedf914ebd983edf5b4277d522ad50246be36ac7ca6a43  99_misc_unclassified/20261228-Windows-recovery-map.tar.gz
99a42aa16f92bec373b0787032cf54afa39640564103905acff0cc5a5e0c0c5c  99_misc_unclassified/20261228-cross-stage-review.tar.gz
```

</details>

## 2026-11-30 旧归档说明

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
