# 电控软件新生第一阶段适应性任务

## 任务详细
- [x] 学习RT-Thread的使用、清楚RT-Thread与HAL的具体关系，并配置出手里单片机可用的BSP
+ 简单了解操作系统中相关概念，此任务注重线程间同步和软件定时器两部分
+ bsp配置完后重点了解`template.uvprojx`，`SConstruct`，`SConscript`，`Kconfig`这几个文件在执行`menuconfig`和`scons --target=mdk5`命令中起到的作用
+ 完成基本任务后可以以某一外设为例，具体说明`Drivers、DeviceDrivers、STM32_HAL`这三个文件夹的具体作用，最终又是如何调用HAL库的，分析流程
- [x] 学习CAN通信协议，并掌握无刷电机相关基本知识
+ 给出计算并配置CAN波特率为1MHz，掌握差分、ID优先级、过滤表以及CAN终端电阻等
+ 掌握RPM，编码器类型、反电动势、电调、减速比、背隙等基本概念，区分电压，电流控制的区别
+ 了解电机基本数学模型，反电动势常数、转矩常数、转动惯量物理意义，清楚电流和转矩的关系
- [x] 完成与电机通信以及数据解析，并能开环控制
+ 将所有数据转化成输出轴的数据，单位：角度（rad）、角速度（rad/s）,推荐角度数据范围(-pi,pi]
+ 保证反馈数据以1000Hz的频率刷新，并通过代码或者其他方式验证
+ 对数据进行合理滤波（如低通滤波）
- [x] 使用rtt软件定时器+使用信号量等方式实现**固定频率**角度串级闭环控制
+ 控制频率自行选择，并分析选取的合理性
+ 控制要求实现两种方式：绝对位置控制和增量位置控制，并保证每次角度转动最小
+ 体会串级pid调参方式，记录心得以及阶跃90°电机响应时间并给出曲线
+ 参数调整完成后：将电机角度设定值采取可调频率与幅值的正弦函数，记录一系列（10-500hz）正弦给定信号下电机的响应曲线，并代码求出设定值与实际角度反馈值的相位差与幅值比
+ 可尝试对控制进一步优化，如设定值的处理（如缓加减速），增加合适前馈等
- [x] 测试对比不同控制算法的控制效果，给出图像对比说明
+ 对比只采取单级pid调参后阶跃90°响应情况，以及手动给予干扰后观察各控制方法下电机恢复情况
+ 调参完成后，也可测试不同负载情况下控制表现效果
+ 有能力可尝试如模糊自适应pid等-效果不一定好
[各种PID.pdf](https://www.yuque.com/attachments/yuque/0/2026/pdf/39231470/1773139427472-692c5424-fc1d-4907-a9d1-296bdd8cb707.pdf)
- [x] 控制完成后使用DJI遥控器完成对电机的控制
- [x] 其他：代码**必须使用**结构体封装，详细了解回调函数，掌握`<font style="color:rgb(25, 27, 31);">arm_math.h</font>`作用，如何开启FPU，建议自行验证效果并记录。了解keil中编译优化，大小端，冯诺依曼与哈佛结构等其他相关知识。

## 任务实现
### 任务1 配Bsp
RT-Thread 是一个嵌入式实时操作系统（RTOS），它为各种硬件平台提供了良好的支持。HAL（Hardware Abstraction Layer，硬件抽象层）是操作系统或应用程序与硬件之间的一个软件层，它的主要目的是将硬件相关的细节与上层软件隔离开来，从而使得操作系统或应用可以更加独立于具体的硬件平台运行。这样做的好处是可以提高系统的可移植性，并简化开发过程。

在 RT-Thread 中，HAL 层是其实现的一部分，它提供了一种方法来处理不同硬件平台上的设备驱动程序和其他底层操作。RT-Thread 的 HAL 实现通常包括了对常见外设的初始化和操作，比如定时器、串口、GPIO（通用输入输出端口）、SPI（串行外设接口）等，这些都通过一个统一的接口来实现。

具体来说，在 RT-Thread 中使用 HAL 层有以下好处：

1. **简化硬件编程**：开发者可以通过标准的 API 调用来控制硬件，而不需要关心硬件的具体实现细节。
2. **增强代码的可移植性**：如果更换了硬件平台，只需要重新配置或编写相应的 HAL 层代码，而不需要改动上层的应用逻辑。
3. **隔离硬件依赖**：HAL 层作为硬件和操作系统之间的桥梁，可以让操作系统的核心部分保持相对纯净，不包含任何特定硬件的细节。

值得注意的是，除了 RT-Thread 自带的 HAL 层之外，一些硬件厂商也会为他们的产品提供专门的 HAL 库，以方便开发者快速地在其硬件平台上部署 RT-Thread 或其他操作系统。此外，像 STM32Cube HAL 库就是由 STMicroelectronics 提供的用于 STM32 微控制器的 HAL，可以与 RT-Thread 结合使用来加速开发过程。

教程：[rt-thread/bsp/stm32/docs/STM32系列BSP制作教程.md at master · RT-Thread/rt-thread](https://github.com/RT-Thread/rt-thread/blob/master/bsp/stm32/docs/STM32%E7%B3%BB%E5%88%97BSP%E5%88%B6%E4%BD%9C%E6%95%99%E7%A8%8B.md)

下面按照教程来配置**STM32H753VIT6**的bsp。

BSP 的制作过程分为如下五个步骤：

1. 复制通用模板
2. 使用 CubeMX 工具配置工程
3. 修改 BSP 中的 Kconfig 文件
4. 修改构建工程相关文件
5. 重新生成工程

#### 步骤1 复制通用模板
将`...\RT-Thread\BspFramework\rt-thread-4.0.2\bsp\stm32\libraries\templates\stm32h7xx`复制到图中位置并改成自己板子的名称

![图 1](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727270388662-3c089cc0-ceb1-4eb1-af56-2db434426921.png)

#### 步骤2 使用 CubeMX 配置工程
打开上述文件夹，找到CubeMX工程

时钟树配置如下

![图 2](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727270599070-105dd5dd-8d18-4374-a8fb-5b932a3f7d26.png)

然后配置USART1，Debug和外部时钟

![图 3](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727270656278-032d828f-ae09-40ac-96ca-b4fe7c1079a2.png)

![图 4](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727270663365-6dc9b77b-79ee-451f-ab71-2153f4878e06.png)

![图 5](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727270678065-123036b2-9e28-462c-a723-3d8a3eddf365.png)

配置完成后按照指定路径生成文件

![图 6](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727270707604-e9528921-5cb3-4fcd-bce5-88d8c3e9e33e.png)

最后保留下述4个文件

![图 7](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727270746134-a43acc38-f0af-4358-8f5f-8b205d7231cf.png)

接下来按照教程所说拷贝初始化函数

**这里需要注意！！！**H7系列板子主时钟和外部时钟函数**不在同一个位置**，所以复制时候需要将**外部时钟函数也复制**到`board.c`中！！！此外，**RTT不会调用外部时钟函数**，所以**需要在主时钟函数内调用外部时钟初始化函数**。

```c
/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
   */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
   */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
  }

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
  }

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 80;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphCommonClock_Config();
}

/**
 * @brief Peripherals Common Clock Configuration
 * @retval None
 */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
   */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
  PeriphClkInitStruct.PLL2.PLL2M = 1;
  PeriphClkInitStruct.PLL2.PLL2N = 12;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 4096;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}
```

需要注意的是需要看手册去修改`board.h`

![图 8](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727271077122-1c45bb74-3a55-4b5f-9ec3-20accece4012.png)

![图 9](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727271142085-64c998b5-e332-46c7-a1e0-7be040ff99e7.png)

按照手册，`STM32_SRAM_SIZE`的值应该是864+4=868；但是我看了原来的`STM32H743IIT6`手册，内部仍然是868的sram，但是他配置是按512k来算的，那么这样来看基本**不需要进行修改**。

![图 10](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727271418885-6b976a16-9d04-4e0d-9452-e3699957dc9e.png)

这里留个记号，一会再看（）

#### 步骤3 修改 Kconfig 选项
找到下图的文件并打开

![图 11](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727271566893-c6b6aadf-aee1-4cf8-b1df-8d2af1bbed33.png)

按照手册修改

![图 12](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727272319590-d8abf4b8-bbfd-402d-8852-a34da03de1dd.png)

只需修改此处即可

#### 步骤4 修改工程构建相关文件
按照手册修改链接脚本

`link.sct`

![图 13](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727273075026-43d09a45-3588-419f-a60a-bcbcb2746fdc.png)

经对比，发现所有数据都是正确的，**无需修改，其他两个文件也是如此**。

在文件`SConscript`中，只需将743改成753即可。

![图 14](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727274091770-ff39f6f7-b854-4618-a46e-3771493ae743.png)

然后打开图示文件

![图 15](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727274344017-30d72f6f-b92e-4e83-b5db-3c779358cb3c.png)

修改此处为753VITx

![图 16](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727274434858-31deb7da-0156-4fb9-a2c8-24ba2105f22c.png)

修改程序下载方式；

按照提示下载Env

[env-windows-v2.0.0.7z](https://www.yuque.com/attachments/yuque/0/2026/7z/39231470/1773139427674-cb6ed98e-65b3-4049-b322-53fb761dc3a9.7z)

按照手册安装Env

然后在自己所配的bsp下打开Env，并输入以下字段

![图 17](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727275848713-e95304cf-5124-408a-8522-b066fd92bc8c.png)

接下来按照教程配置即可

生产project文件编译，若发现报错，则需要找到报错文件

![图 18](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727357299495-b8ca77c3-5052-4fb7-900d-a441736c5750.png)

找见目录`...\RT-Thread\BspFramework\rt-thread-4.0.2\bsp\stm32\stm32h753-vet6\board\CubeMX_Config\Src\stm32h7xx_hal_msp.c`

添加这一行代码

```c
#include <drv_common.h>
```

![图 19](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727357379335-da93ca1c-0f63-4313-a595-7826b8846bfd.png)

保存后再编译

![图 20](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727357499628-7e8bc999-9bad-4b21-bb6a-1a7842bc802c.png)

#### 已配好的库
[stm32h753-vet6.zip](https://www.yuque.com/attachments/yuque/0/2026/zip/39231470/1773139427810-0bfb4f51-944e-44c3-85da-775d3d7f1429.zip)

### 任务2 Bsp上增加CAN部分内容
需要在bsp上实现CAN通信。

#### 教程部分
我先看教程学了一下CAN通信

![图 21](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727513762987-fffad08a-5b3b-4993-8659-00f171c7b3d7.png)

![图 22](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727512940670-8fe59388-7c96-4351-8338-1c1c6da05af4.png)教程中讲到CAN的配置，由于电机需要的CAN波特率是1MBps，所以要用各种各样的手段来使波特率小于等于1MBps。其中，`Prescaler`为**分频**，CAN所处总线频率除以该分频就是CAN的频率；两个`Time`分别是两个时间元，分别对应**传播段+相位缓冲段1**和**相位缓冲段2**；最下面那个`Jump Width`是同步段。所得波特率就是`45M(总线频率) / 9(分频) / ( 2(时间元1占用时间) + 2(时间元2占用时间) + 1(同步段占用时间) ) = 1MBps`

如果是**自收自发**，则采用**循环模式**；如果是**主机发从机或外设**，选择**正常模式**即可。由于我们需要驱动电机，则选择正常模式。

先附上一些必要的额外加入的代码

首先是一些宏定义

```c
// 滤波器编号
#define CAN_FILTER(x) ((x) << 3)
// 接收队列
#define CAN FIFO_0 (0 << 2)
#define CAN_FIFO_1 (1 << 2)
// 标准帧或扩展帧
#define CAN_STDID (0 << 1)
#define CAN_EXTID (1 << 1)
// 数据帧或遥控帧
#define CAN_DATA_TYPE (O << 0)
#define CAN_REMOTE_TYPE (1 << 0)
```

初始化配置函数定义

```c
/**
 * @brief 初始化CAN总线
 * @param hcan CAN编号
 * @paramCallback Function 处理回调函数
 */
void CAN_Init(CAN_HandleTypeDef *hcan)
```

初始化配置函数调用

```c
CAN_Init(&hcan1);
```

#### 实际操作
但是打开CubeMX发现，STM32H7系列板子没有CAN通信，取而代之的是FDCAN。

这样只能想办法使其兼容，否则无法完成与电机的通信。

打开CubeMX，找到FDCAN相关内容。

配置FDCAN时，发现时钟树不兼容，所以需要手动改时钟树

![图 23](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727516507304-3a1e9700-545c-447f-beeb-d86ca1bac597.png)

修改后

![图 24](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727516765390-aa646af6-5d1a-4daa-b055-3a2ff00d5108.png)

观察手册，可以发现FDCAN1和FDCAN2都在APB1总线上，所以使用APB1的频率计算波特率。

![图 25](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727516746221-abe945a5-7758-4e60-a15d-5d9266b0699b.png)

找到APB1总线

![图 26](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727516876530-e02eeb94-4c6f-466c-865a-06b27788c83a.png)

可以看到APB1总线的外设频率是100MHz。

然后开始FDCAN的配置。以下是需要修改的内容，其他地方默认即可。

![图 27](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727518163141-092d8a80-a959-4330-9d75-545626a979aa.png)

![图 28](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727518219217-f0021396-2985-410f-9681-c7b48da3a812.png)

需要注意的是，第二张图的这三个数字可以任意选择，但**原则是使波特率在1MBps及以下**。

前面我选的同步段时间默认为1，这样计算：`10M(APB1总线频率) / 5(分频) / ( 1(同步段) + 13(时间元1) + 6(时间元2) ) = 1MBps`，这里时间元1和2的选取也有一定的讲究。

![图 29](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727518443158-5e8e6dd6-5e41-4b03-855c-d5b809a87757.png)

由上图显而易见，BS1+SyncSeg大BS2小时，采样点后移，BS1+SyncSeg小BS2大时，采样点前移。采样点不宜太前或太后，一碗水端平即可。

然后就可以生成文件了。

**由于时钟树变化，所以还需要按照原来配bsp的步骤修改相应文件。**

将新的时钟树相关函数再次复制到`board.c`中

在FDCAN初始化文件的用户代码中，添加以下部分启用FIFO：

```c
  /* USER CODE BEGIN FDCAN1_Init 2 */
    //配置RX滤波器
    FDCAN1_RXFilter.IdType=FDCAN_STANDARD_ID;                       //标准ID
    FDCAN1_RXFilter.FilterIndex=0;                                  //滤波器索引
    FDCAN1_RXFilter.FilterType=FDCAN_FILTER_MASK;                   //滤波器类型
    FDCAN1_RXFilter.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;           //过滤器0关联到FIFO0
    FDCAN1_RXFilter.FilterID1=0x0000;                               //32位ID
    FDCAN1_RXFilter.FilterID2=0x0000;                               //如果FDCAN配置为传统模式的话，这里是32位掩码
    if(HAL_FDCAN_ConfigFilter(&hfdcan1,&FDCAN1_RXFilter)!=HAL_OK) //滤波器初始化
        {
            Error_Handler();
        }
    HAL_FDCAN_Start(&hfdcan1);                               //开启FDCAN
    HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);
  /* USER CODE END FDCAN1_Init 2 */
```

这段代码中的过滤器设置尤为重要，此处使用的是掩码模式，掩码模式和IP地址中的子网掩码原理一样，掩码为1的位必须与指定值相同才可通过，此代码中掩码为全0意味着将接收所有主机发来的信息。

初始化就到这里，接下来就是转入到rtt中使用。

首先需要修改Kconfig

```c
menu "Hardware Drivers Config"

config SOC_STM32H753VI
    bool
    select SOC_SERIES_STM32H7
    select RT_USING_COMPONENTS_INIT
    select RT_USING_USER_MAIN
    default y

menu "Onboard Peripheral Drivers"

endmenu

menu "On-chip Peripheral Drivers"

    config BSP_USING_GPIO
        bool "Enable GPIO"
        select RT_USING_PIN
        default y

    menuconfig BSP_USING_UART
        bool "Enable UART"
        default y
        select RT_USING_SERIAL
        if BSP_USING_UART
            config BSP_USING_UART1
                bool "Enable UART1"
                default y

        endif

    menuconfig BSP_USING_CAN
        bool "Enable CAN"
        default n
        select RT_USING_CAN
        if BSP_USING_CAN
            config BSP_USING_CAN1
                bool "Enable CAN1"
                default n

            config BSP_USING_CAN2
                bool "Enable CAN2"
                default n

            config RT_CAN_USING_HDR
                bool "Enable CAN RX HDR"
                depends on BSP_USING_CAN &&(BSP_USING_CAN1||BSP_USING_CAN2)
                default n
        endif

    menuconfig BSP_USING_FDCAN
        bool "Enable FDCAN"
        default n
        select RT_USING_FDCAN
        if BSP_USING_FDCAN
            config BSP_USING_FDCAN1
                bool "using FDCAN1"
                default n
            config BSP_USING_FDCAN2
                bool "using FDCAN2"
                default n
            config RT_CAN_USING_HDR
                bool "using hardware filter"
                default n
        endif

    source "../libraries/HAL_Drivers/Kconfig"

endmenu

menu "Board extended module Drivers"

endmenu

endmenu

```

然后打开Env将这些外设全部打开。重新生成project文件。

##### bug处理
由于4.0.2的rtt官方库没有FDCAN配置，所以使用学长们修复的rt-thread-hero库。

仍然出现报错，则将文件夹`...\libraries\STM32F4xx_HAL\CMSIS\Include`中的文件

[cmsis_compiler.h](https://www.yuque.com/attachments/yuque/0/2026/h/39231470/1773139428022-b9c631f8-690c-4433-9a57-269aba90d181.h)

复制到`...\libraries\STM32H7xx_HAL\CMSIS\Include`中即可。

**<----由于H7系列仍有问题，以下内容皆以STM32F446VET6为基础实现---->**

### 任务3 RT-Thread学习
学习教程：[7.创建线程的理论分析_哔哩哔哩_bilibili](https://www.bilibili.com/video/BV17U4y1K7EL/?p=7&spm_id_from=pageDriver&vd_source=9262ed693b2c84b4301a66290c5b4724)

#### 线程
什么是线程：运行中的函数，被暂停运行的函数。

怎么保存线程：被暂停瞬间的CPU寄存器的值，保存进栈里。

线程三要素：（序号为创建线程的顺序）

![图 30](https://cdn.nlark.com/yuque/0/2024/jpeg/39231470/1727580963340-f5336bf3-a264-4ecb-9c71-92cd27395ec2.jpeg)

创建线程示例函数：

```c
#define THREAD PRIORITY     15      //设置线程优先级
#define THREAD STACK SIZE   512     //设置线程栈大小
#define THREAD TIMESLICE    15      //设置线程时间片大小

static char thread1_stack[1024];    //设置线程1的内存栈
static struct rt_thread_thread1;    //定义线程1句柄

static struct rt_thread *thread2;   //定义线程2句柄指针

/*线程1的入口函数 */
static void threadl_entry(void *parameter){
    ...
}
```

```c
/* 初始化静态线程1，名称是thread1，入口是thread1_entry */
rt_thread_init(&thread1,                            //线程句柄
               "thread1",                           //线程名字
               thread1_entry,                       //入口函数
               RT_NULL,                             //入口函数参数
               &thread1_stack[0],                   //线程栈起始地址
               sizeof(thread1_stack),               //栈大小
               THREAD PRIORITY,                     //线程优先级
               THREAD TIMESLICE);                   //线程时间片大小
/* 启动线程1 */
rt_thread_startup(&thread1);

/* 创建动态线程2，名称是thread2，入口是thread2_entry */
thread2 = rt_thread_create("thread2",               //线程名字
                           thread2_entry,           //入口函数
                           RT_NULL,                 //入口函数参数
                           THREAD_STACK_SIZE,       //栈大小
                           THREAD_PRIORITY,         //线程优先级
                           THREAD TIMESLICE);       //线程时间片大小

/* 判断创建结果,再启动线程2 */
if(thread2 != RT_NULL)
    rt_thread_startup(thread2);
```

事实上，这些内容都能在官方给的例程上面找到，直接使用即可。

#### CAN
根据官方文档：[RT-Thread 文档中心](https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/device/can/can?id=can-%e8%ae%be%e5%a4%87%e4%bd%bf%e7%94%a8%e7%a4%ba%e4%be%8b)

can的使用都是基于一个新线程，在线程里面进行读取或写入数据。

根据这个特性，可以写出CAN的配置函数。

首先需要写出can设备名，以can1为例（H7板为fdcan1）

```c
#define CAN_DEV_NAME       "can1"      /* CAN 设备名称 */
```

CAN初始化函数：

```c
/* can初始化 */
void can_init(void)
{
        /* 查找 CAN 设备 */
        can_dev = rt_device_find(CAN_DEV_NAME);
        /* 以中断接收及发送方式打开 CAN 设备 */
        rt_device_open(can_dev, RT_DEVICE_FLAG_INT_TX | RT_DEVICE_FLAG_INT_RX);
        /* 设置 CAN 通信的波特率为 1Mbit/s*/
        rt_device_control(can_dev, RT_CAN_CMD_SET_BAUD, (void *)CAN1MBaud);
        /* 设置 CAN 的工作模式为正常工作模式 */
        rt_device_control(can_dev, RT_CAN_CMD_SET_MODE, (void *)RT_CAN_MODE_NORMAL);
}
```

CAN接收函数（只需在主函数调用`can_sample_receive`即可）

```c
/* 接收例程 */
/* 接收数据回调函数 */
static rt_err_t can_rx_call(rt_device_t dev, rt_size_t size)
{
    /* CAN 接收到数据后产生中断，调用此回调函数，然后发送接收信号量 */
    rt_sem_release(&rx_sem);

    return RT_EOK;
}

static void can_rx_thread(void *parameter)
{
    struct rt_can_msg rxmsg = {0};

    /* 设置接收回调函数 */
    rt_device_set_rx_indicate(can_dev, can_rx_call);

    while (1)
    {
        /* hdr 值为 - 1，表示直接从 uselist 链表读取数据 */
        rxmsg.hdr = -1;
        /* 阻塞等待接收信号量 */
        rt_sem_take(&rx_sem, RT_WAITING_FOREVER);
        /* 从 CAN 读取一帧数据 */
        rt_device_read(can_dev, 0, &rxmsg, sizeof(rxmsg));

        NowValue.angle = ( (int16_t)rxmsg.data[0] << 8 ) | rxmsg.data[1];
        NowValue.rpm = ( (int16_t)rxmsg.data[2] << 8 ) | rxmsg.data[3];
        NowValue.moment_current = ( (int16_t)rxmsg.data[4] << 8 ) | rxmsg.data[5];
        NowValue.temperature = (int16_t)rxmsg.data[6];

        /* 打印数据 ID 及内容 */
        //rt_kprintf("ID:%x\tmessege:\t%d,%d,%d,%d\n", rxmsg.id, NowValue.angle,NowValue.rpm,NowValue.moment_current,NowValue.temperature);
        rt_thread_mdelay(10);
    }
}


void can_sample_receive(void)
{
    rt_thread_t thread;

    /* 初始化 CAN 接收信号量 */
    rt_sem_init(&rx_sem, "rx_sem", 8, RT_IPC_FLAG_FIFO);

    /* 创建数据接收线程 */
    thread = rt_thread_create("can_rx", can_rx_thread, RT_NULL, 1024, 5, 50);

    /* 开启线程 */
        rt_thread_startup(thread);
}
```

需要注意的是，`NowValue`是转化读取的数据，可以自己设置，我这里将其转化为电机发出的数据。

CAN发送函数（只需在主函数调用`can_sample_send`即可）

```c
/* 发送例程 */
static void can_tx_thread(void *parameter)
{
    struct rt_can_msg msg = {0};
    msg.id = 0x1FF;              /* ID 为 0x1FF */
    msg.ide = RT_CAN_STDID;     /* 标准格式 */
    msg.rtr = RT_CAN_DTR;       /* 数据帧 */
    msg.len = 8;                /* 数据长度为 8 */

    while(1)
    {
        /* 待发送的 8 字节数据 */
        //rt_memset(msg.data,0,sizeof(msg.data));
        msg.data[0] = 0x00;
        msg.data[1] = 0x00;
        msg.data[2] = (int8_t)(int16_t)(send_data >> 8);
        msg.data[3] = (int8_t)(int16_t)send_data;
        msg.data[4] = 0x00;
        msg.data[5] = 0x00;
        msg.data[6] = 0x00;
        msg.data[7] = 0x00;

        /* 发送一帧 CAN 数据 */
        rt_device_write(can_dev, 0, &msg, sizeof(msg));
        rt_thread_mdelay(10);
    }
}

void can_sample_send(void)
{
        rt_thread_t thread;

    /* 创建数据接收线程 */
    thread = rt_thread_create("can_tx", can_tx_thread, RT_NULL, 1024, 5, 50);

        /* 开启线程 */
    rt_thread_startup(thread);
}
```

最后在主函数调用

```c
/* can */
can_init();
can_sample_send();
can_sample_receive();
/* can */
```

#### 定时器
根据官方文档：[RT-Thread 文档中心](https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/timer/timer?id=%e5%ae%9a%e6%97%b6%e5%99%a8%e5%ba%94%e7%94%a8%e7%a4%ba%e4%be%8b)

与CAN的配置类似，定时器也是添加一个线程来实现。

首先需要启动定时器

```c
static struct rt_timer timer1;
```

然后检查清理之前的定时器

```c
/* 检查，清理上次的定时器 */
static void check_timer_exist(void)
{
   if (rt_object_find("timer1", RT_Object_Class_Timer) != RT_NULL)
   {
       rt_timer_detach(&timer1);
   }
}
```

接下来需要写定时器的**超时函数**，这个相当于**定时器中断**，但是比它更为高级。

```c
/* 定时器 1 超时函数 */
static void timeout1(void* parameter)
{
    ...
}
```

这样就可以写初始化函数了，这里包括创建关于定时器的线程。

```c
/* 定时器初始化 */
void Timer_init(void)
{
    /* 检查，清理上次的定时器 */
    check_timer_exist();
    /* 初始化定时器 */
    rt_timer_init(&timer1, "timer1",  /* 定时器名字是 timer1 */
                timeout1, /* 超时时回调的处理函数 */
                RT_NULL, /* 超时函数的入口参数 */
                10, /* 定时长度，以 OS Tick 为单位，即 10 个 OS Tick */  //这里一个OS Tick为 1ms
                RT_TIMER_FLAG_PERIODIC); /* 周期性定时器 */

    /* 启动定时器 */
    rt_timer_start(&timer1);
}
```

这样在主函数中就可以直接调用了。

```c
/* timer */
Timer_init();
/* timer */
```

### 任务4 使电机转起来，调pid
学习官方例程后，做出以下配置：

```c
#include <rtdevice.h>
#include <board.h>

#define LED0_PIN GET_PIN(A, 0)
#define CAN_DEV_NAME "can1" /* CAN 设备名称 */

static rt_device_t can_dev;        /* CAN 设备句柄 */
static struct rt_semaphore rx_sem; /* 用于接收消息的信号量 */

struct rt_can_msg msg = {0}; /* CAN 消息 */
struct rt_can_msg rxmsg = {0};
rt_size_t size = 0;
rt_err_t err = 0;
int16_t send_data = 1200;

/* 接收例程 */
/* 接收数据回调函数 */
static rt_err_t can_rx_call(rt_device_t dev, rt_size_t size)
{
  /* CAN 接收到数据后产生中断，调用此回调函数，然后发送接收信号量 */
  rt_sem_release(&rx_sem);

  return RT_EOK;
}

static void can_tx_thread(void *parameter)
{
  while (1)
  {
    msg.id = 0x1FF;         /* ID 为 0x1FF */
    msg.ide = RT_CAN_STDID; /* 标准格式 */
    msg.rtr = RT_CAN_DTR;   /* 数据帧 */
    msg.len = 8;            /* 数据长度为 8 */
    /* 待发送的 8 字节数据 */
    msg.data[0] = 0x00;
    msg.data[1] = 0x00;
    msg.data[2] = (int8_t)(int16_t)(send_data >> 8);
    msg.data[3] = (int8_t)(int16_t)send_data;
    msg.data[4] = 0x00;
    msg.data[5] = 0x00;
    msg.data[6] = 0x00;
    msg.data[7] = 0x00;
    size = rt_device_write(can_dev, 0, &msg, sizeof(msg));
    rt_thread_mdelay(10);
  }
}

typedef struct{
    int16_t angle;                              //机械角度
    int16_t rpm;                                    //转速
    int16_t moment_current;             //实际转矩电流
    int8_t temperature;                     //电机温度
}GetValue;

int main(void)
{
//int count = 1;
  rt_thread_t thread;
  // /* set LED0 pin mode to output */
  rt_pin_mode(LED0_PIN, PIN_MODE_OUTPUT);
  rt_pin_write(LED0_PIN, PIN_HIGH);
  /* 初始化 CAN 接收信号量 */
  rt_sem_init(&rx_sem, "rx_sem", 8, RT_IPC_FLAG_FIFO);


  /* 查找 CAN 设备 */
  can_dev = rt_device_find(CAN_DEV_NAME);
    /* 以中断接收及发送方式打开 CAN 设备 */
    rt_device_open(can_dev, RT_DEVICE_FLAG_INT_TX | RT_DEVICE_FLAG_INT_RX);
    /* 设置 CAN 通信的波特率为 1Mbit/s*/
    rt_device_control(can_dev, RT_CAN_CMD_SET_BAUD, (void *)CAN1MBaud);
    /* 设置 CAN 的工作模式为正常工作模式 */
    rt_device_control(can_dev, RT_CAN_CMD_SET_MODE, (void *)RT_CAN_MODE_NORMAL);


  /* 设置接收回调函数 */
  rt_device_set_rx_indicate(can_dev, can_rx_call);

  thread = rt_thread_create("can_tx", can_tx_thread, RT_NULL, 1024, 5, 50);
  rt_thread_startup(thread);

  while (1)
  {

    // rt_thread_mdelay(50);
    //  rt_pin_write(LED0_PIN, PIN_LOW);
    //  rt_pin_write(LED0_PIN, !rt_pin_read(LED0_PIN));
    //  rt_thread_mdelay(250);

    /* hdr 值为 - 1，表示直接从 uselist 链表读取数据 */
    rxmsg.hdr = -1;
    // /* 阻塞等待接收信号量 */
     rt_sem_take(&rx_sem, RT_WAITING_FOREVER);
    /* 从 CAN 读取一帧数据 */
    rt_device_read(can_dev, 0, &rxmsg, sizeof(rxmsg));

        GetValue NowValue;
        NowValue.angle = ( (int16_t)rxmsg.data[0] << 8 ) | rxmsg.data[1];
        NowValue.rpm = ( (int16_t)rxmsg.data[2] << 8 ) | rxmsg.data[3];
        NowValue.moment_current = ( (int16_t)rxmsg.data[4] << 8 ) | rxmsg.data[5];
        NowValue.temperature = (int16_t)rxmsg.data[6];

    /* 打印数据 ID 及内容 */
    rt_kprintf("ID:%x\tmessege:\t%d,%d,%d,%d\n", rxmsg.id, NowValue.angle,NowValue.rpm,NowValue.moment_current,NowValue.temperature);

    rt_pin_write(LED0_PIN, PIN_HIGH);
    rt_thread_mdelay(500);
    rt_pin_write(LED0_PIN, PIN_LOW);
    rt_thread_mdelay(500);
  }
}

```

打开串口发现各种参数都能成功输出了。

![图 31](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727684831743-e6270590-45f6-4fc8-83cb-f80ab26276ad.png)

由于输入的是电压参考值，而反馈的是转速，所以需要将转速值转为输出电压值。这里可以通过线性回归来拟合这个关系。

首先进行多次采样。

| 转速/rpm | 电压参考值（-25000~25000） |
| --- | --- |
| 3 | 500 |
| 12 | 1200 |
| 29 | 2400 |
| 45 | 3600 |
| 65 | 4800 |
| 136 | 10000 |
| 210 | 15000 |
| 280 | 20000 |

最后得到的拟合关系为：`F(x) = 70.13783072447707*x+349.06150436348616`

这仅适用于正值，所以需要将该映射拓展到负数。经验证，可得出以下函数：

```c
//转速换算电压
float F(float x)
{
    return x > 0 ? (70.13783072447707f * x + 349.06150436348616f) : x == 0 ? 0 : (70.13783072447707f * x - 349.06150436348616f);
}
```

**需要注意的是：这种方式除去了死区**。

我选择添加的Pid是**角速度（转速）**和**角度**。考虑到云台电机需要维持定角度，所以做串级Pid时要将**角度pid**写到**外环**，**速度pid**写到**内环**。

（pid代码在智能车赛相关代码提到，这里不再赘述）

调参时，先调外环部分。

```c
void Angle_Pid_Init(void)
{
    // 初始化角速度结构体
    memset(&AngleLoc_Pid, 0, 1);
    AngleLoc_Pid.kp = 1.0;
    AngleLoc_Pid.kd = 0;
    AngleLoc_Pid.ki = 0.1; //0.1
    AngleLoc_Pid.freq = 0.001;
    AngleLoc_Pid.i_limit = 5;
}
void Angle_Ctr(int16_t goal_angle,int16_t now_angle)
{
        //限制角度范围在0~360内
        AngleLoc_Pid.goal = (float)goal_angle;

        float now_turned_angle = (float)(now_angle) / 8192 * 360;

        //角度闭环pid，使用位置式
        Location_Pid(&AngleLoc_Pid, now_turned_angle);

        //串级pid，将角度pid的结果作为角速度pid的目标值
        //AngleSpeed_Ctr(AngleLoc_Pid.u);
}
```

这里需要注意，返回值应为负值。

```c
Angle_Ctr(180,NowValue.angle);
send_data = (int16_t) F(-AngleLoc_Pid.u);
```

曲线如下：

![图 32](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727747153761-c9357d2a-85aa-4950-8156-5374362518c2.png)

然后继续调内环。

```c
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     角度闭环
// 参数说明     void
// 返回参数     void
// 使用示例     AngleCtr_Init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void Angle_Ctr(int16_t goal_angle,int16_t now_angle,int16_t now_rpm)
{
        //限制角度范围在0~360内
    AngleLoc_Pid.goal = (float)goal_angle;

        float now_turned_angle = (float)(now_angle) / 8192 * 360;

        //角度闭环pid，使用位置式
        Location_Pid_For_Angle(&AngleLoc_Pid, now_turned_angle);

        //串级pid，将角度pid的结果作为角速度pid的目标值
        AngleSpeed_Ctr(AngleLoc_Pid.u,now_rpm);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     角速度闭环初始化
// 参数说明     void
// 返回参数     void
// 使用示例     AngleSpeedCtr_Init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void AngleSpeed_Ctr(float angle_u,int16_t now_rpm)
{
        //目标值为角度环的输出值
        AngleSpd_Pid.goal = angle_u;

        //角度闭环pid，使用位置式
        Location_Pid(&AngleSpd_Pid, now_rpm);
}
```

这样电机就可以任意转动了。

这里需要注意的是：**电机在0度和359度之间会突变**。为了防止该现象，需要对角度环的误差值做一些处理：

```c
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     位置式pid 云台控制使用
// 参数说明     *pid pid名称  actual 实际值
// 返回参数     void
// 使用示例     Location_Pid_For_Angle(Spd_pidL,Speed);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void Location_Pid_For_Angle(Lpid_menber *pid, float actual)
{
    float e = actual - pid->goal;

        if(e>180)e-=360;
        if(e<-180)e+=360;

    //储存累计偏差值
    pid->ei += e * pid->freq;
    //积分限幅
    if(pid->ei > pid->i_limit) pid->ei = pid->i_limit;
    else if(pid->ei < -pid->i_limit) pid->ei = -pid->i_limit;
    //位置式pid
    pid->u = pid->kp*e + pid->kd*(e-pid->e_last)/pid->freq + pid->ki*pid->ei;
    //储存上次偏差值
    pid->e_last = e;

}
```

经过调整，得出一套参数

```c
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     角速度pid初始化
// 参数说明     void
// 返回参数     void
// 使用示例     AngleSpd_Pid_Init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void AngleSpd_Pid_Init(void)
{
    // 初始化角速度结构体
    memset(&AngleSpd_Pid, 0, 1);

    // 初始化pid参数
    AngleSpd_Pid.kp = 0.4;
    AngleSpd_Pid.ki = 0;
    AngleSpd_Pid.kd = 0.001;
    AngleSpd_Pid.freq = 0.01;
    AngleSpd_Pid.i_limit = 5;
}


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     角度pid初始化
// 参数说明     void
// 返回参数     void
// 使用示例     Angle_Pid_Init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void Angle_Pid_Init(void)
{
    // 初始化角度结构体
    memset(&AngleLoc_Pid, 0, 1);
    AngleLoc_Pid.kp = 1.0;
    AngleLoc_Pid.kd = 0;
    AngleLoc_Pid.ki = 0.1; //0.1
    AngleLoc_Pid.freq = 0.01;
    AngleLoc_Pid.i_limit = 5;
}
```

然后就是完善一下定时器内容，将计算pid的程序写到定时器中。

根据教程[RT-Thread 文档中心](https://www.rt-thread.org/document/site/#/rt-thread-version/rt-thread-standard/programming-manual/timer/timer?id=%e5%ae%9a%e6%97%b6%e5%99%a8%e5%ba%94%e7%94%a8%e7%a4%ba%e4%be%8b)

可以写出图示代码

```c
/* 定时器的控制块 */
static struct rt_timer timer1;

/* 定时器 1 超时函数 */
static void timeout1(void* parameter)
{
        Angle_Ctr(send_angle,NowValue.angle,NowValue.rpm);
//          send_data = (int16_t) F(-AngleLoc_Pid.u);
            send_data  = (int16_t) F(AngleSpd_Pid.u);
}

/* 检查，清理上次的定时器 */
static void check_timer_exist(void)
{
   if (rt_object_find("timer1", RT_Object_Class_Timer) != RT_NULL)
   {
       rt_timer_detach(&timer1);
   }
}
```

主函数作以下配置

```c
/* 检查，清理上次的定时器 */
  check_timer_exist();
  /* 初始化定时器 */
  rt_timer_init(&timer1, "timer1",  /* 定时器名字是 timer1 */
                timeout1, /* 超时时回调的处理函数 */
                RT_NULL, /* 超时函数的入口参数 */
                10, /* 定时长度，以 OS Tick 为单位，即 10 个 OS Tick */  //这里一个OS Tick为 1ms
                RT_TIMER_FLAG_PERIODIC); /* 周期性定时器 */

    /* 启动定时器 */
  rt_timer_start(&timer1);
```

若要以电机初始位置为基准去定角度转动，则只需作如下修改：（此时定时器周期为1000ms）

```c
uint8_t add_flag = 0; //是否采用增量式角度闭环
int16_t Standard_Angle; //角度初始值 作为基准
int16_t Use_Angle; //相对角度值

/* 定时器 1 超时函数 */
static void timeout1(void* parameter)
{

        if(add_flag<=5){ //记录第五次的值
            Standard_Angle = NowValue.angle;
            add_flag++;
        }else{
            add_flag = 6; //停止记录
        }

        Use_Angle = NowValue.angle - Standard_Angle;
        if(Use_Angle < 0) Use_Angle += 8192;
        if(Use_Angle > 8191) Use_Angle -= 8192;

        Angle_Ctr(send_angle,Use_Angle,NowValue.rpm);
//          send_data = (int16_t) F(-AngleLoc_Pid.u);
        send_data  = (int16_t) F(AngleSpd_Pid.u);
}
```

#### 阶跃90°响应情况

![图 33](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727877958591-57657863-699a-4c05-9ee1-6af7bd6c92f2.png)

可以观测出响应时间约为0.8s。

##### 效果展示
*原稿中的嵌入内容未随 Markdown 导出。*

#### 正弦波响应情况
只需输入以下内容即可：（此时定时器周期为100ms）

```c
/* 定时器 2 超时函数 */
static void timeout2(void* parameter)
{
            float Period=100,omiga = 2 * 3.14159f / Period;
            send_angle = 180 + (int16_t)(180 * sin(omiga * (float)tim2_cnt));

            tim2_cnt++;
            if(tim2_cnt>=Period)tim2_cnt=0;
}
```

![图 34](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727879170712-72c6f5f7-6efd-4efe-9c50-b042bea68c11.png)

##### 效果展示
*原稿中的嵌入内容未随 Markdown 导出。*

### 任务5 遥控器部分
遥控器需要使用DBUS协议。

观察原理图，找到DBUS对应外设，并合理连线。

![图 35](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727867946298-034e8819-5f8a-4447-a5ab-05806b11c3f5.png)

根据数据手册进行以下修改：

![图 36](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727868149429-3479f8f5-2839-40e7-96e6-9d65efcf5c7e.png)

![图 37](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727869318933-4d2cea01-8ebb-44d7-b80e-f0d57c97020e.png)

**这里需要注意：由于加了校验位，所以位长应为9位！！！**

然后Kconfig部分添加`UART6`

![图 38](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727875723457-2d3b98fa-378b-4338-b00e-32ab844fdca7.png)

注意在menuconfig中打开UART6

然后重新生成mdk5

添加学长给的文件
[Remote.rar](https://www.yuque.com/attachments/yuque/0/2026/rar/39231470/1773139428228-3c0378c1-35cc-429b-9e3a-24b9f932caba.rar)

然后对应位置进行修改。找到遥控器数值变化的参数

![图 39](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727875902324-2e3392c5-ae8d-4d28-910a-1bdaa0c54f37.png)

通过串口发送这些值，了解遥控器遥感对应数值。

![图 40](https://cdn.nlark.com/yuque/0/2024/png/39231470/1727875972562-b4cbffd1-1596-4f17-9064-d73276495ebc.png)

然后可以通过一定的映射来改变角度

```c
int16_t Remote_TurnTo_Angle(uint16_t remote_value)
{
        int16_t turned_angle =  (int16_t) ( ((float)remote_value - 1024 ) / 660 * 90 );
        turned_angle %= 360;
        return turned_angle;
}
```

根据这个公式，可以在定时器内部写出以下代码：（此时定时器周期为100ms）

```c
/* 定时器 2 超时函数 */
static void timeout2(void* parameter)
{
        if(RC_data.Remote_Data.ch2 != 1024 && RC_data.Remote_Data.ch0 ==1024) send_angle = Remote_TurnTo_Angle(RC_data.Remote_Data.ch2);
        else if(RC_data.Remote_Data.ch2 == 1024 && RC_data.Remote_Data.ch0 !=1024){
            send_angle += Remote_TurnTo_Angle(RC_data.Remote_Data.ch0);
            send_angle %= 360;
        }
        else send_angle = 0;
}
```

效果如下：

*原稿中的嵌入内容未随 Markdown 导出。*

## 代码下载
代码已上传到gitee：[zhr/HERO_2024_Task](https://gitee.com/Herobrine12345619/hero_2024_-task/tree/%E7%AC%AC%E4%BA%8C%E6%AC%A1%E4%BB%BB%E5%8A%A1/)

## 参考文章
STM32H753VIT6数据手册：[STM32H753VIT6 -PDF数据手册-参考资料-立创商城](https://item.szlcsc.com/datasheet/STM32H753VIT6/778161.html)

CAN教程：[【中科大RM电控合集】小白也能看懂的CAN通信+STM32CubeMX编程_哔哩哔哩_bilibili](https://www.bilibili.com/video/BV1HY411D7Ar/?spm_id_from=333.337.search-card.all.click&vd_source=9262ed693b2c84b4301a66290c5b4724)

H7系列板子FDCAN兼容普通CAN：[STM32H7 FDCAN兼容普通CAN使用 基于CubeMX配置_stm32cubeide h7配置fdcan作为普通can-CSDN博客](https://blog.csdn.net/Fairchild_1947/article/details/122877178#:~:text=%E6%9C%AC%E6%96%87%E7%9A%86%E5%9C%A8%E4%BB%8B%E7%BB%8D%E5%A6%82%E4%BD%95%E9%80%9A%E8%BF%87#:~:text=%E6%9C%AC%E6%96%87%E7%9A%86%E5%9C%A8%E4%BB%8B%E7%BB%8D%E5%A6%82%E4%BD%95%E9%80%9A%E8%BF%87)

GM6020手册：[https://rm-static.djicdn.com/tem/17348/RoboMaster%20GM6020%E7%9B%B4%E6%B5%81%E6%97%A0%E5%88%B7%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E20231013.pdf](https://rm-static.djicdn.com/tem/17348/RoboMaster%20GM6020%E7%9B%B4%E6%B5%81%E6%97%A0%E5%88%B7%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E20231013.pdf)

线性回归网站：[线性回归|线性拟合|在线拟合工具-91数学网](https://nihe.91maths.com/linear.php#:~:text=%E5%9C%A8%E7%BA%BF%E7%BA%BF%E6%80%A7%E5%9B%9E%E5%BD%92%E5%B7%A5%E5%85%B7%EF%BC%9A%E9%80%9A)
