# 冻结安装的 CPU 独立核验

[安装绑定、源码包、首处分歧及命令](../../../evidence/garage/planar_reference_01/v32_cpu/README.md) 均与首轮未简化和后续配对独立保存。seal.py 只导入安装中的数值导航模块，package.py 打包并直接核查隔离源码导入。两个程序均不执行外部启动器或写入已建安装。
