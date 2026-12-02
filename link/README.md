# link/

联动编排核心模块（**源码待上传**）。

本目录放自研的编排层代码，不含任何厂商库源码。

- core.py — 设备连接管理 + 动作组执行引擎 + 急停；硬件调用在此单线程串行化
- sequence.py — 动作组模型与 STEP_DEFS（单一事实来源）
- drivers.py — 夹爪 / 电机驱动封装，参数先校验后下发
- faults.py — EL05 六位故障位图解码
- zero.py — 各轴手动置零基准
- logbus.py — 双库日志汇聚
- server.py — HTTP 服务（单端口 8770）

命名约定：模块名全小写下划线；对外接口变更需同步更新 selftest.py。
