# AXI DMA 控制器项目

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Verilog](https://img.shields.io/badge/Verilog-SystemVerilog-blue.svg)](https://en.wikipedia.org/wiki/SystemVerilog)
[![Author](https://img.shields.io/badge/Author-czz-green.svg)](https://github.com/czz-zzc)

## 项目简介

本项目是一个高性能的AXI DMA（直接内存访问）控制器的完整RTL实现，支持基于APB总线的配置接口和AXI4总线的数据传输接口。该控制器具备灵活的跳跃传输模式，可用于各种SoC芯片中的高效数据搬运场景。

### 核心特性

- 🚀 **高性能数据传输**: 基于AXI4总线，支持burst传输模式
- 📋 **APB配置接口**: 标准APB从设备接口，便于CPU配置和控制
- 🔄 **跳跃传输模式**: 支持源地址和目标地址的跳跃传输，适用于2D数据块传输
- ⚡ **可配置参数**: 支持传输长度、突发长度等参数的灵活配置
- 🛡️ **错误检测**: 内置错误检测和状态报告机制
- 🔧 **自动化工具**: 集成了寄存器自动生成和模块自动连线工具

## 项目架构

### 整体架构图

```mermaid
graph TB
    subgraph "AXI DMA 控制器"
        CSR[DMA CSR<br/>APB从设备接口<br/>寄存器控制]
        CORE[DMA Core<br/>AXI4主设备接口<br/>数据传输引擎]
        
        CSR -->|控制信号| CORE
        CORE -->|状态反馈| CSR
    end
    
    subgraph "外部接口"
        CPU[CPU/处理器<br/>APB主设备]
        MEM[内存/外设<br/>AXI4从设备]
    end
    
    CPU -->|APB总线| CSR
    CORE -->|AXI4总线| MEM
    
    style CSR fill:#e3f2fd,stroke:#1976d2
    style CORE fill:#e8f5e8,stroke:#388e3c
    style CPU fill:#fff3e0,stroke:#f57c00
    style MEM fill:#f3e5f5,stroke:#7b1fa2
```

### 模块层次结构

```
dma_top (顶层模块)
├── u_dma_csr (配置寄存器模块)
│   ├── u_apb2reg_if (APB接口转换)
│   └── u_dma_reg (寄存器逻辑)
└── u_dma_core (DMA核心模块)
    ├── u_dma_fsm (状态机控制)
    ├── u_dma_rd_slice (读数据切片)
    └── u_dma_axi2fifo (AXI接口)
```

## 功能详解

### 1. 配置寄存器 (dma_csr.v)

#### 主要寄存器列表

| 偏移地址 | 寄存器名称 | 描述 | 访问类型 |
|---------|-----------|------|----------|
| 0x00 | DMA_VERSION | DMA版本号 | RO |
| 0x04 | DMA_CTRL | DMA控制寄存器 | RW |
| 0x0C | SINGLE_LENGTH | 单次传输字节数 | RW |
| 0x10 | TOTAL_LENGTH | 总传输字节数 | RW |
| 0x14 | SRC_ADDR | 源地址 | RW |
| 0x18 | DST_ADDR | 目标地址 | RW |
| 0x1C | JUMP_NUM | 跳跃次数 | RW |
| 0x20 | SRC_JUMP_GAP | 源地址跳跃间隔 | RW |
| 0x24 | DST_JUMP_GAP | 目标地址跳跃间隔 | RW |
| 0x2C | DMA_STATUS | DMA状态寄存器 | RO |
| 0x30 | ERROR_CLEAR | 错误清除寄存器 | WO |

#### 跳跃传输模式说明

DMA控制器支持2D数据块的跳跃传输模式：

```
源数据布局 (以图像为例):
行0: [A0][A1][A2][A3] gap [B0][B1][B2][B3] gap [C0][C1][C2][C3]
行1: [A4][A5][A6][A7] gap [B4][B5][B6][B7] gap [C4][C5][C6][C7]
     ↑-single_length-↑     ↑-single_length-↑
     ↑--------src_jump_gap--------↑

配置示例：
- single_length = 16 bytes (传输A0-A3)
- jump_num = 3 (传输3次)
- src_jump_gap = 32 bytes (从A0跳到B0的距离)
- dst_jump_gap = 16 bytes (目标地址连续)
```

### 2. DMA核心 (dma_core.v)

#### 数据传输流程

```mermaid
sequenceDiagram
    participant CPU
    participant CSR as DMA CSR
    participant CORE as DMA Core
    participant AXI as AXI Bus
    participant MEM as Memory
    
    CPU->>CSR: 配置传输参数
    CPU->>CSR: 启动DMA (start=1)
    CSR->>CORE: 传递配置参数
    
    loop 跳跃传输
        CORE->>AXI: 发起读请求
        AXI->>MEM: 读取源数据
        MEM->>AXI: 返回数据
        AXI->>CORE: 接收数据
        
        CORE->>AXI: 发起写请求
        AXI->>MEM: 写入目标地址
        MEM->>AXI: 写入完成
        
        CORE->>CORE: 更新地址指针
    end
    
    CORE->>CSR: 传输完成中断
    CSR->>CPU: 中断通知
```

#### 状态机设计

DMA核心采用有限状态机控制传输流程：

- **IDLE**: 空闲状态，等待启动信号
- **READ**: 读取源数据状态
- **WRITE**: 写入目标地址状态
- **JUMP**: 地址跳跃状态
- **DONE**: 传输完成状态
- **ERROR**: 错误处理状态

## 编程接口

### 基本使用流程

以下是使用DMA控制器进行数据传输的基本流程：

```c
// DMA配置和启动伪代码
void dma_transfer_example() {
    // 1. 配置传输参数
    apb_write(0x0C, 1000);        // single_length: 1000字节
    apb_write(0x10, 1000*4);      // total_length: 4000字节
    apb_write(0x14, 0x10000);     // src_addr: 源地址
    apb_write(0x18, 0x80000);     // dst_addr: 目标地址
    apb_write(0x1C, (4<<16)|1);   // jump_num: 4次跳跃
    apb_write(0x20, 0x1000);      // src_jump_gap: 源跳跃间隔
    apb_write(0x24, 0);           // dst_jump_gap: 目标连续
    
    // 2. 清除之前的状态
    apb_write(0x04, 0);           // 清除DMA控制位
    
    // 3. 启动DMA传输
    apb_write(0x04, 1);           // 启动DMA
    
    // 4. 等待传输完成中断
    wait_for_interrupt();         // 等待中断
}

// 中断处理函数
void DMA_IRQHandler() {
    uint32_t status = apb_read(0x2C);  // 读取状态寄存器
    
    if (status & 0x02) {               // 检查错误标志
        printf("DMA传输错误\n");
        apb_write(0x30, 1);            // 清除错误中断
    } else if (status & 0x01) {        // 检查完成标志
        printf("DMA传输完成\n");
        apb_write(0x04, 0);            // 清除完成中断
    }
}
```

### 注意事项

1. **地址对齐**: 读写地址必须按3bit对齐（即8字节对齐）
2. **中断处理**: RTL自带中断机制，需要在中断处理函数中清除中断标志
3. **错误处理**: 传输过程中如发生错误，需要通过错误清除寄存器复位DMA状态

## 仿真验证

### 测试平台

项目提供了完整的仿真验证环境：

```
tb/
├── tb_top.v          # 顶层测试平台
├── axi_ram.v         # AXI内存模型
└── 仿真数据文件
```

### 运行仿真

```bash
# 进入验证目录
cd verif

# 运行完整仿真流程
make all                # 编译、仿真、查看波形

# 或者分步运行
make vcs               # 编译
make sim               # 仿真
make verdi             # 查看波形
```

### 仿真配置

仿真环境支持以下配置：
- VCS编译器
- Verdi波形查看器
- FSDB波形格式
- 完整的时序和功能验证

## 自动化工具

### 1. 寄存器自动生成工具 (gen_reg.py)

该工具可从Excel文件自动生成Verilog寄存器模块：

```bash
# 基本用法
python bin/gen_reg.py doc/dma_reg.xlsx -o rtl/src/

# 生成并行实现（非数组）
python bin/gen_reg.py doc/dma_reg.xlsx -o rtl/src/ -p
```

**支持特性：**
- 多种寄存器类型：RW、RO、W1C、W1P
- 变长寄存器数组
- 自动地址解码
- 位域操作支持

### 2. 自动连线工具 (autowire)

AutoWire工具可自动生成顶层模块并完成信号连接：

```bash
cd bin/autowire

# 生成DMA顶层模块
python autowire.py -i vcn_dma.yaml -o ../../rtl/src/ -d
```

**配置文件示例 (vcn_dma_top.yaml)：**
```yaml
top_module: dma_top

rtl_path:
  - ../src/dma_csr.v
  - ../src/dma_core.v

instances:
  - module: dma_csr
    name: u_dma_csr
  - module: dma_core
    name: u_dma_core

connections:
  u_dma_csr.csr_dma_version: 16'habcd
  u_dma_csr.csr_dma_done: intr_dma_done
  u_dma_csr.csr_dma_err: intr_dma_err

top_add:
  - intr_dma_done
  - intr_dma_err
```

## 构建和集成

### 文件列表

项目的主要RTL文件：

```
rtl/src/
├── dma_top.v          # 顶层模块（自动生成）
├── dma_csr.v          # 配置寄存器模块（自动生成）
├── dma_core.v         # DMA核心模块（自动生成）
├── dma_reg.v          # 寄存器逻辑（自动生成）
├── dma_fsm.v          # DMA状态机
├── dma_axi2fifo.v     # AXI接口模块
├── dma_fifo.v         # 内部FIFO
├── dma_slice.v        # 数据切片模块
└── apb2reg_if.v       # APB接口转换
```

### 综合和时序

- **工艺支持**: 与工艺无关的RTL设计
- **时钟域**: 单时钟域设计，简化时序约束
- **面积优化**: 模块化设计，支持可选功能裁剪
- **时序优化**: 流水线设计，支持高频运行

## 性能指标

### 理论性能

- **最大传输带宽**: 受限于AXI总线位宽和时钟频率
- **延迟**: 流水线设计，最小化传输延迟
- **支持的传输大小**: 1字节 - 4GB
- **地址范围**: 32位地址空间

### 实际测试数据

| 参数 | 典型值 | 说明 |
|------|--------|------|
| 时钟频率 | 200MHz | 在TSMC 28nm工艺下 |
| 传输带宽 | 1.6GB/s | 64位数据位宽@200MHz |
| 最小传输粒度 | 8字节 | 受地址对齐限制 |
| 最大突发长度 | 256拍 | AXI4协议限制 |

## 版本历史

### v1.0 (当前版本)
- ✅ 完整的DMA控制器实现
- ✅ APB配置接口支持
- ✅ AXI4数据传输接口
- ✅ 跳跃传输模式支持
- ✅ 错误检测和中断机制
- ✅ 完整的仿真验证环境
- ✅ 自动化工具集成

### 规划中的功能
- 🔄 支持AXI4-Stream接口
- 🔄 多通道DMA支持
- 🔄 散布/聚集传输模式
- 🔄 链式描述符模式

## 开发和贡献

### 开发环境要求

- **EDA工具**: VCS/Verdi (推荐) 或其他Verilog仿真器
- **Python环境**: Python 3.7+ (用于自动化工具)
- **依赖库**: openpyxl, pyverilog, pyyaml

### 代码规范

- 遵循SystemVerilog IEEE 1800标准
- 使用4空格缩进
- 信号命名采用下划线分隔
- 模块名使用小写+下划线

### 贡献指南

1. Fork本仓库
2. 创建特性分支 (`git checkout -b feature/AmazingFeature`)
3. 提交更改 (`git commit -m 'Add some AmazingFeature'`)
4. 推送到分支 (`git push origin feature/AmazingFeature`)
5. 开启Pull Request

## 许可证

本项目基于MIT许可证开源 - 详见 [LICENSE](LICENSE) 文件。

## 联系方式

- **作者**: czz
- **邮箱**: [项目相关问题]
- **GitHub**: [项目问题和讨论](https://github.com/czz-zzc/axi_dma/issues)

## 致谢

感谢以下开源项目和工具对本项目的支持：
- [PyVerilog](https://github.com/PyHDI/Pyverilog) - Verilog解析器
- [AutoWire](bin/autowire/) - 自动连线工具

---

**AXI DMA Controller** - 让高性能数据传输更简单！🚀
