/*********************************************************************************************************************
* STC32G144K Opensourec Library ����STC32G144K ��Դ�⣩��һ�����ڹٷ� SDK �ӿڵĵ�������Դ��
* Copyright (c) 2022 SEEKFREE ��ɿƼ�
*
* ���ļ���STC ��Դ���һ����
*
* STC32G144K ��Դ�� ���������
* �����Ը���������������ᷢ���� GPL��GNU General Public License���� GNUͨ�ù�������֤��������
* �� GPL �ĵ�3�棨�� GPL3.0������ѡ��ģ��κκ����İ汾�����·�����/���޸���
*
* ����Դ��ķ�����ϣ�����ܷ������ã�����δ�������κεı�֤
* ����û�������������Ի��ʺ��ض���;�ı�֤
* ����ϸ����μ� GPL
*
* ��Ӧ�����յ�����Դ���ͬʱ�յ�һ�� GPL �ĸ���
* ���û�У������<https://www.gnu.org/licenses/>
*
* ����ע����
* ����Դ��ʹ�� GPL3.0 ��Դ����֤Э�� ������������Ϊ���İ汾
* ��������Ӣ�İ��� libraries/doc �ļ����µ� GPL3_permission_statement.txt �ļ���
* ����֤������ libraries �ļ����� �����ļ����µ� LICENSE �ļ�
* ��ӭ��λʹ�ò����������� ���޸�����ʱ���뱣����ɿƼ��İ�Ȩ����������������
*
* �ļ�����          
* ��˾����          �ɶ���ɿƼ����޹�˾
* �汾��Ϣ          �鿴 libraries/doc �ļ����� version �ļ� �汾˵��
* ��������          MDK FOR C251
* ����ƽ̨          STC32G144K
* ��������          https://seekfree.taobao.com/
*
* �޸ļ�¼
* ����              ����           ��ע
* 2025-11-12        ��W            first version
********************************************************************************************************************/


#include "zf_common_fifo.h"
#include "zf_common_interrupt.h"

#include "zf_driver_gpio.h"
#include "zf_driver_soft_iic.h"
#include "zf_driver_uart.h"
#include "zf_driver_delay.h"
#include "zf_driver_exti.h"

#include "zf_device_type.h"
#include "zf_device_config.h"
#include "zf_device_mt9v03x.h"
#include "zf_device_mt9v03x_dma.h"






// ��Ҫ���õ�����ͷ������ �����������޸Ĳ���
const int16 mt9v03x_set_confing_buffer[MT9V03X_CONFIG_FINISH][2]=
{
    {MT9V03X_INIT,              0},                                     // ����ͷ��ʼ��ʼ��

    {MT9V03X_AUTO_EXP,          MT9V03X_AUTO_EXP_DEF},                  // �Զ��ع�����
    {MT9V03X_EXP_TIME,          MT9V03X_EXP_TIME_DEF},                  // �ع�ʱ��
    {MT9V03X_FPS,               MT9V03X_FPS_DEF},                       // ͼ��֡��
    {MT9V03X_SET_COL,           MT9V03X_W},                             // ͼ��������
    {MT9V03X_SET_ROW,           MT9V03X_H},                             // ͼ��������
    {MT9V03X_LR_OFFSET,         MT9V03X_LR_OFFSET_DEF},                 // ͼ������ƫ����
    {MT9V03X_UD_OFFSET,         MT9V03X_UD_OFFSET_DEF},                 // ͼ������ƫ����
    {MT9V03X_GAIN,              MT9V03X_GAIN_DEF},                      // ͼ������
};

//-------------------------------------------------------------------------------------------------------------------
// �������     ������������ͷ�ع�ʱ��
// ����˵��     light           �趨�ع�ʱ��
// ���ز���     uint8           1-ʧ�� 0-�ɹ�
// ʹ��ʾ��     mt9v03x_set_exposure_time(100);                 // ���øú���ǰ���ȳ�ʼ������
// ��ע��Ϣ     �����ع�ʱ��Խ��ͼ��Խ��
//              ����ͷ�յ������ݷֱ��ʼ�FPS��������ع�ʱ��������õ����ݹ���
//              ��ô����ͷ��������������ֵ
//-------------------------------------------------------------------------------------------------------------------
uint8 mt9v03x_set_exposure_time (uint16 light)
{
    uint8 return_state = mt9v03x_sccb_set_exposure_time(light);
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// �������     ������ͷ�ڲ��Ĵ�������д����
// ����˵��     addr            ����ͷ�ڲ��Ĵ�����ַ
// ����˵��     dat            ��Ҫд�������
// ���ز���     uint8           1-ʧ�� 0-�ɹ�
// ʹ��ʾ��     mt9v03x_set_reg(addr, dat);                    // ���øú���ǰ���ȳ�ʼ������
// ��ע��Ϣ
//-------------------------------------------------------------------------------------------------------------------
uint8 mt9v03x_set_reg (uint8 addr, uint16 dat)
{
    uint8 return_state = mt9v03x_sccb_set_reg(addr, dat);
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// �������     MT9V03X SCCB ��ʼ��
// ����˵��     void
// ���ز���     uint8           0-�ɹ� x-ʧ��
// ʹ��ʾ��     mt9v03x_sccb_init();
// ��ע��Ϣ
//-------------------------------------------------------------------------------------------------------------------
uint8 mt9v03x_sccb_init (void)
{
    uint8 return_state  = 1;
    soft_iic_info_struct mt9v03x_iic_struct;


    soft_iic_init(
        &mt9v03x_iic_struct, 0,
        MT9V03X_COF_IIC_DELAY,
        MT9V03X_COF_IIC_SCL,
        MT9V03X_COF_IIC_SDA);
    
    if(!mt9v03x_sccb_check_id(&mt9v03x_iic_struct))
    {

        return_state = mt9v03x_sccb_set_config(&mt9v03x_set_confing_buffer[0][0]);
    }

    return return_state;
}


//-------------------------------------------------------------------------------------------------------------------
// �������     MT9V03X ����ͷ��ʼ��
// ����˵��     void
// ���ز���     uint8           0-�ɹ� x-ʧ��
// ʹ��ʾ��     mt9v03x_init();
// ��ע��Ϣ     
//-------------------------------------------------------------------------------------------------------------------
uint8 mt9v03x_init (void)
{
    uint8 loop_count    = 0;
    uint8 return_state  = 0;
    
    do
    { 
        return_state = mt9v03x_sccb_init();

        if(!return_state)
        {
            gpio_init(MT9V03X_D0_PIN, GPI, GPIO_LOW, GPI_PULL_UP);
            gpio_init(MT9V03X_D1_PIN, GPI, GPIO_LOW, GPI_PULL_UP);
            gpio_init(MT9V03X_D2_PIN, GPI, GPIO_LOW, GPI_PULL_UP);
            gpio_init(MT9V03X_D3_PIN, GPI, GPIO_LOW, GPI_PULL_UP);
            gpio_init(MT9V03X_D4_PIN, GPI, GPIO_LOW, GPI_PULL_UP);
            gpio_init(MT9V03X_D5_PIN, GPI, GPIO_LOW, GPI_PULL_UP);
            gpio_init(MT9V03X_D6_PIN, GPI, GPIO_LOW, GPI_PULL_UP);
            gpio_init(MT9V03X_D7_PIN, GPI, GPIO_LOW, GPI_PULL_UP);

            gpio_init(FIFO_WE_PIN,   GPO, 0, GPO_PUSH_PULL);
            gpio_init(FIFO_WRST_PIN, GPO, 1, GPO_PUSH_PULL);
            gpio_init(FIFO_RCK_PIN,  GPO, 1, GPO_PUSH_PULL);
            gpio_init(FIFO_OE_PIN,   GPO, 0, GPO_PUSH_PULL);
            gpio_init(FIFO_RRST_PIN, GPO, 1, GPO_PUSH_PULL);
            gpio_init(FIFO_VSY_PIN,  GPI, 1, GPI_PULL_UP);

            // Ĭ���ж����ȼ���ߣ�DMA���ȼ����
            mt9v03x_dma_init((uint8 *)&mt9v03x_image[0][0], MT9V03X_IMAGE_SIZE, 2, 3, 3);   
            
            exit_init(INT1_P33, BOTH);
            // Ĭ���ж����ȼ����
            interrupt_set_priority(INT1_IRQn, 3);                               
            
            break;
        }
    }while(0);
    
    return return_state;
}

