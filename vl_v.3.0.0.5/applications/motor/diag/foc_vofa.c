/**
 *******************************************************************************
 * @file  foc_vofa.c
 * @brief VOFA+ JustFloat 19 閫氶亾杈撳嚭锛圲SART1 + DMA2 CH0锛? *
 *        寮曡剼锛歅A1 = USART3_RX(FUNC_33)锛孭A2 = USART3_TX(FUNC_32)
 *        锛圥B12/PB13 淇濈暀缁?CAN1锛? *        甯ф牸寮忥細19 涓?little-endian float + 00 00 80 7F锛?Inf 缁撳熬锛? *        閫氶亾涓庡弬鑰?FOC 宸ョ▼涓€鑷达紙浣嶇疆/鐢垫祦/瑙掑害/閫熷害鍏ㄩ摼璺級
 *
 *        鍙戦€佹柟寮忥細
 *          2026-11-18 璧锋敼涓恒€孌MA 鍏ㄨ礋璐ｃ€嶏紝涓庡弬鑰冨伐绋?foc_xl_v.2.1.3 鐨? *          Usart3_HW_StartTxDma 涓€鑷达細CPU 涓嶅啓鏁版嵁瀵勫瓨鍣紝鏁村抚 80 瀛楄妭
 *          鐢?DMA2 CH0 鎼畬銆傚惎鍔ㄩ『搴忚 foc_vofa_send() 鐨勬敞閲娿€? *          甯ч€氭柇鐨勭‘璁や粛鍦ㄧ嚎绋嬩笂涓嬫枃杞锛圱C && TX_CPLT锛夛紝涓嶇敤 DMA 涓柇
 *          鈥斺€?鐞嗙敱瑙?foc_vofa_poll_tc() 鐨勬敞閲娿€? *******************************************************************************
 */

#include "foc_vofa.h"

#if FOC_VOFA_ENABLE

#include "foc_control.h"
#include "foc_current_loop.h"
#include "hw_encoder.h"
#include "cfg_motor.h"
#include "../foc/core/foc_run.h"
#include "foc_speed_loop.h"
#include "foc_position_loop.h"
#include "../../lift/lift_angle.h"       /* ch18 = 涓惧崌瑙?*/
#include "../../swing/swing_angle.h"     /* ch19 = tube angle (deg) */
#include "../../config/dir_config.h"
#include "../../angle/abs_enc_monitor.h"  /* ch10 = dev1/ABZ 传动比 x1000 */

#include "hc32_ll_aos.h"
#include "hc32_ll_dma.h"
#include "hc32_ll_usart.h"

#include <rtthread.h>
#include <finsh.h>
#include <string.h>

/*---------------------------------------------------------------------------
 * 鍐呴儴鐘舵€? *---------------------------------------------------------------------------*/
static uint8_t s_tx_buf[FOC_VOFA_FRAME_BYTES] __attribute__((aligned(4)));

static volatile uint8_t  s_inited;
static volatile uint8_t  s_enabled;
static volatile uint8_t  s_busy;
static volatile uint8_t  s_test_pending;  /* t_vofa test 璇锋眰锛岀敱瀹氭椂鍣ㄧ嚎绋嬫秷璐?*/
static volatile uint16_t s_busy_ms;       /* 鏈抚宸茬瓑寰呯殑姣鏁?*/

/* 璇婃柇璁℃暟锛歵_vofa 鍙煡鐪?*/
static volatile uint32_t s_tx_frames;   /* 鍙戣捣杩囩殑甯ф暟 */
static volatile uint32_t s_tx_done;     /* DMA 瀹屾垚鐨勫抚鏁?*/
static volatile uint32_t s_tx_timeout;  /* 瓒呮椂/閰嶇疆澶辫触寮哄埗澶嶄綅鐨勫抚鏁?*/
static volatile int32_t  s_cnt_rc;      /* 鏈€杩戜竴娆?DMA_SetTransCount 杩斿洖鍊?*/
static volatile int32_t  s_ch_rc;       /* 鏈€杩戜竴娆?DMA_ChCmd(ENABLE) 杩斿洖鍊?*/

/* 娉㈢壒鐜囪嚜妫€缁撴灉锛坱_vofa 鍙煡锛夛細
 * 0 = 閰嶇疆琛ㄧ畻鍑虹殑 BRR 宸叉纭啓杩涘瘎瀛樺櫒
 * 1 = 鍐欏叆鍊间笌 FOC_VOFA_BRR_EXPECT 涓嶇锛堟椂閽熼厤缃彉浜?/ 閫変簡涓嶆敮鎸佺殑妗ｄ綅锛? * 瑙?foc_vofa_init() 閲岀殑璇存槑锛欴DL 鍦ㄧ畻涓嶅嚭 BRR 鏃?*涓嶅啓瀵勫瓨鍣?*锛? * 涓嶆煡灏变細闈欓粯鎸夊浣嶅€煎彂涔辩爜銆?*/
static volatile uint8_t  s_baud_ok;

static struct rt_timer s_vofa_timer;      /* 旧实现，保留但不再启动 */

/* 【2026-12-02】独立发送线程 */
static struct rt_thread s_vofa_thread;
static rt_uint8_t s_vofa_stack[FOC_VOFA_THREAD_STACK] __attribute__((aligned(8)));

static void foc_vofa_timer_cb(void *parameter);   /* 前向声明：线程入口要用 */

static void foc_vofa_thread_entry(void *parameter)
{
    (void)parameter;

    while (1) {
        foc_vofa_timer_cb(RT_NULL);
        rt_thread_mdelay(FOC_VOFA_PERIOD_MS);
    }
}

/*---------------------------------------------------------------------------
 * 闈為樆濉炲彂閫佷竴甯э紙DMA 鍏ㄨ礋璐ｏ級
 *
 * 鍙戦€侀『搴忥紙涓庡弬鑰冨伐绋?Usart3_HW_StartTxDma 閫愯瀵瑰簲锛夛細
 *   鈶?纭繚 TX 澶勪簬鍏抽棴鎬侊紙涓婁竴甯ф敹灏炬椂宸插叧锛岃繖閲屾槸骞傜瓑鍏滃簳锛? *   鈶?娓?TC 鏍囧織
 *   鈶?婧愬湴鍧€ = &s_tx_buf[0]锛屼紶杈撻暱搴?= 80锛堟暣甯э級
 *   鈶?DMA_ChCmd(ENABLE)
 *   鈶?USART_FuncCmd(TX, ENABLE)
 *   鈶?纭欢鎸?TXE 璇锋眰閫愬瓧鑺傛妸 80 瀛楄妭鎼埌 DR锛孋PU 鍏ㄧ▼涓嶇 DR
 *
 * 銆愪负浠€涔堣繖鏍疯兘璺戦€氾紙鎻℃墜鑰岄潪鐩茬亴锛夈€? *   USART3_TI 瀵瑰簲鐨勮姹傛潯浠舵槸 TXE锛堝彂閫佹暟鎹瘎瀛樺櫒绌猴級銆? *   姣忓啓涓€娆?DR锛孴XE 绔嬪埢鐢?1鈫?锛涜瀛楄妭绉诲叆绉讳綅瀵勫瓨鍣ㄥ悗 TXE 鍙堝洖 1锛? *   鎵嶄骇鐢熶笅涓€娆¤姹傘€侱MA 鏄?涓€娆¤姹傛惉涓€涓瓧鑺?鐨勬彙鎵嬪紡鎼繍锛? *   鍥犳涓嶅瓨鍦?涓€鍙ｆ皵鎶?80 瀛楄妭鍊掕繘 1 瀛楄妭娣?DR"鐨勬儏鍐碉紝
 *   閫氶亾鎻愬墠浣胯兘涔熶笉浼氫涪鏁版嵁 鈥斺€?瀹冨彧鏄仠鍦ㄥ師鍦扮瓑 TXE 鍙?1銆? *
 * 銆愰『搴忔寜鍙傝€冨伐绋嬫潵锛屼笉鍋?绛変环绠€鍖?銆? *   DMA_ChCmd(ENABLE) 鏀惧湪 TX ENABLE 涔嬪墠锛屼笌鍙傝€冨伐绋嬮€愯涓€鑷淬€? *   涓よ€呭樊鍑犲崄涓懆鏈燂紝鍔熻兘涓婄瓑浠凤紱淇濇寔涓€鑷存槸涓轰簡灏嗘潵瀵圭収鎺掓煡鏃? *   涓よ竟浠ｇ爜鍙互閫愯瀵瑰簲锛屼笉蹇呭啀鎺ㄤ竴閬嶆椂搴忋€? *
 * 鎵€鏈?DMA 瀵勫瓨鍣ㄦ搷浣滈兘鍙湪 timer 绾跨▼閲屾墽琛岋紝閬垮厤 DDL DMA_ChCmd()
 * 鍐呴儴闈欐€佺姸鎬佽涓柇閲嶅叆銆? *---------------------------------------------------------------------------*/
static void foc_vofa_send(const float *ch)
{
    uint8_t i;

    if ((s_inited == 0u) || (s_enabled == 0u) || (s_busy != 0u)) {
        return;
    }

    for (i = 0u; i < FOC_VOFA_CH_NUM; i++) {
        (void)memcpy(&s_tx_buf[i * 4u], &ch[i], 4u);
    }
    /* JustFloat 甯у熬锛?x7F800000 = +Inf锛屽皬绔?*/
    s_tx_buf[FOC_VOFA_FLOAT_BYTES + 0u] = 0x00u;
    s_tx_buf[FOC_VOFA_FLOAT_BYTES + 1u] = 0x00u;
    s_tx_buf[FOC_VOFA_FLOAT_BYTES + 2u] = 0x80u;
    s_tx_buf[FOC_VOFA_FLOAT_BYTES + 3u] = 0x7Fu;

    s_busy    = 1u;
    s_busy_ms = 0u;

    /* 鈶?姣忓抚浠?TX 鍏抽棴鎬佽捣姝ャ€傛敹灏炬椂宸插叧锛岃繖閲屾槸骞傜瓑鍏滃簳锛?     * 淇濊瘉 TXE/TC 澶勪簬纭畾鐘舵€侊紝涓嶅彈涓婁竴甯т腑鏂垨瓒呮椂璺緞鐨勬畫鐣欏奖鍝嶃€?*/
    USART_FuncCmd(FOC_VOFA_USART, USART_TX, DISABLE);

    /* 鈶?娓?TC 鏍囧織 */
    DMA_ClearTransCompleteStatus(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_TC_FLAG);

    /* 鈶?鏁村抚浜ょ粰 DMA锛氭簮鍦板潃鎸囧悜棣栧瓧鑺傦紝闀垮害鍚抚灏惧叡 80 瀛楄妭 */
    (void)DMA_SetSrcAddr(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_CH,
                         (uint32_t)&s_tx_buf[0]);

    s_cnt_rc = DMA_SetTransCount(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_CH,
                                 (uint16_t)FOC_VOFA_FRAME_BYTES);
    if (s_cnt_rc != LL_OK) {
        s_busy = 0u;
        s_tx_timeout++;
        return;
    }

    /* 鈶?浣胯兘閫氶亾锛圱X 浠嶅叧锛孌MA 绛夌涓€涓?TXE 璇锋眰锛?*/
    s_ch_rc = DMA_ChCmd(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_CH, ENABLE);
    if (s_ch_rc != LL_OK) {
        s_busy = 0u;
        s_tx_timeout++;
        return;
    }

    /* 鈶?鏈€鍚庡紑 TX锛屽紑濮嬮€愬瓧鑺傛惉杩愭暣甯?*/
    USART_FuncCmd(FOC_VOFA_USART, USART_TX, ENABLE);

    s_tx_frames++;
}

/*---------------------------------------------------------------------------
 * DMA 瀹屾垚杞锛堝彧鍦?timer 绾跨▼璋冪敤锛? *   瀹屾垚鏉′欢蹇呴』鍚屾椂婊¤冻锛? *     1) DMA TC 缃綅锛?0 瀛楄妭閮藉凡鍐欏叆 DR锛? *     2) USART TX_CPLT 缃綅锛堟渶鍚庝竴涓瓧鑺傚凡瀹屽叏绉诲嚭锛屽寘鎷仠姝綅锛? *   纭鍚庡叧 TX銆佹竻鏍囧織銆佸叧 DMA 閫氶亾锛岄伩鍏嶅熬瀛楄妭琚笅涓€甯ф埅鏂€? *   寮傚父锛氳秴杩?FOC_VOFA_TX_TIMEOUT_MS 浠嶆湭瀹屾垚 -> 寮哄埗鍏抽€氶亾骞跺浣? *
 * 銆愪负浠€涔堜笉鐢?DMA 浼犺緭瀹屾垚涓柇锛堣繖閲屾槸鍒绘剰涓嶆惉鍙傝€冨伐绋嬬殑鍋氭硶锛夈€? *   鍙傝€冨伐绋嬬殑 HW_DmaTc_ISR 鍦ㄤ腑鏂噷杩欐牱鏀跺熬锛? *       while (TX_CPLT != SET) __NOP();   鈫?鍦?ISR 閲岃嚜鏃? *   瀹冭窇鍦ㄨ８鏈?main 寰幆涓婏紝鑷棆鏈€澶氫竴涓瓧绗︽椂闂达紙@115200 鈮?87us锛夛紝
 *   鏃犳墍璋撱€備絾鏈伐绋嬫槸 RT-Thread + 20kHz FOC 鐢垫祦鐜細
 *   DMA2_TC0 涓?FOC 鐨?DMA1_BTC2 鍚屽睘 DMA 涓柇婧愩€佷紭鍏堢骇鐩歌繎锛? *   鍦?ISR 閲岀┖杞?87us 浼氱洿鎺ュ悶鎺?1~2 涓?20kHz 鎺у埗鍛ㄦ湡锛堟瘡鍛ㄦ湡 50us锛夛紝
 *   琛ㄧ幇涓虹數娴佺幆鎶栧姩鐢氳嚦澶辨帶銆? *   鎵€浠ヨ繖閲屼繚鎸?绾跨▼杞鏀跺熬"鐨勭粨鏋勶紝骞朵笖**鍏抽棴璇ラ€氶亾鐨勪腑鏂姹?*
 *   锛圕HCTL.IE=0 + INTMASK1 灞忚斀 TC锛夛紝璁?DMA2_TC0 瀹屽叏涓嶄骇鐢熶腑鏂紝
 *   浠庢牴涓婃秷闄ゆ姠鍗?FOC 鐢垫祦鐜殑鍙兘銆? *   浠ｄ环鍙槸鏀跺熬鏈€澶氬欢鍚?1ms锛屽抚鐜囦笉鍙楀奖鍝嶏紙瑙佷笅鏂归€熺巼鏍哥畻锛夈€? *
 * 銆愰€熺巼鏍哥畻锛氬抚鑰楁椂鐢辨尝鐗圭巼鍐冲畾锛岄厤缃〃閲岄€愭。鍒椾簡瀹為檯鍊笺€? *   80 瀛楄妭 脳 10bit = 800bit锛屾瘡甯ц€楁椂 = 800 / 娉㈢壒鐜囷細
 *     @115200  鈫?6.94ms/甯? > 1ms 鍛ㄦ湡 鈬?鐗╃悊涓婁笉鍙兘 1kHz锛? *                s_busy 浼氭寔缁负 1锛屽疄闄呭抚鐜囪鍘嬪埌绾?144Hz銆? *     @576000  鈫?1.39ms/甯? > 1ms 鍛ㄦ湡 鈬?瀹為檯绾?720Hz銆? *     @921600  鈫?0.87ms/甯? < 1ms 鍛ㄦ湡 鈬?绾?1kHz锛屽伓鍙戜涪甯с€? *   鎯崇ǔ瀹?1kHz 鍙湁 921600 妗ｈ兘鍋氬埌銆? *   锛坆oot_table.c 閲?vofa 閭ｄ竴琛岀殑娉ㄩ噴宸叉敼涓?鐢?FOC_VOFA_BAUD_SEL 鍐冲畾"锛? *     鍘熷厛鍐欑殑 921600 涓庡ご鏂囦欢榛樿妗?115200 涓嶄竴鑷达紝鏄仐鐣欑瑪璇€傦級
 *---------------------------------------------------------------------------*/
static void foc_vofa_poll_tc(void)
{
    if (s_busy == 0u) {
        return;
    }

    if ((DMA_GetTransCompleteStatus(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_TC_FLAG) == SET) &&
        (USART_GetStatus(FOC_VOFA_USART, USART_FLAG_TX_CPLT) == SET)) {
        USART_FuncCmd(FOC_VOFA_USART, USART_TX, DISABLE);
        USART_ClearStatus(FOC_VOFA_USART,
                          (USART_FLAG_TX_EMPTY | USART_FLAG_TX_CPLT));
        DMA_ClearTransCompleteStatus(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_TC_FLAG);
        (void)DMA_ChCmd(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_CH, DISABLE);
        s_busy    = 0u;
        s_busy_ms = 0u;
        s_tx_done++;
        return;
    }

    if (++s_busy_ms >= FOC_VOFA_TX_TIMEOUT_MS) {
        /* 瓒呮椂鏀跺熬锛氬繀椤绘妸 TX 涔熷叧鎺夈€?         * 鑻ュ彧鍏抽€氶亾涓嶅叧 TX锛屼笅涓€甯ц繘 foc_vofa_send() 鏃?TX 鍙兘浠嶆槸寮€鐨勶紝
         * "鍏抽棴鎬佽捣姝?鐨勫墠鎻愯鐮村潖 鈬?澶嶄綅鐨勮繖涓€甯т細鏁村抚鐏岃繘 DR 涓㈡暟鎹€?*/
        USART_FuncCmd(FOC_VOFA_USART, USART_TX, DISABLE);
        (void)DMA_ChCmd(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_CH, DISABLE);
        DMA_ClearTransCompleteStatus(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_TC_FLAG);
        s_busy    = 0u;
        s_busy_ms = 0u;
        s_tx_timeout++;
    }
}

/*---------------------------------------------------------------------------
 * 1ms 閲囨牱 + 鍙戦€侊紙timer 绾跨▼锛? *---------------------------------------------------------------------------*/
static void foc_vofa_timer_cb(void *parameter)
{
    float   ch[FOC_VOFA_CH_NUM];
    uint8_t i;
    int32_t c;

    (void)parameter;

    if ((s_inited == 0u) || (s_enabled == 0u)) {
        return;
    }

    foc_vofa_poll_tc();          /* 妫€鏌ヤ笂涓€甯ф槸鍚﹀畬鎴?*/
    if (s_busy != 0u) {
        return;
    }

    if (s_test_pending != 0u) {
        s_test_pending = 0u;
        for (i = 0u; i < FOC_VOFA_CH_NUM; i++) {
            ch[i] = (float)i;
        }
        foc_vofa_send(ch);
        return;
    }

    /* 涓庡弬鑰?FOC 宸ョ▼ Foc_AdcDebug_VofaFill 鐨勫墠 16 閫氶亾涓€鑷达紙ch16 璧蜂负涓氬姟瀹氬埗锛?*/
    ch[0]  = g_pos_target_rev * CFG_FOC_POS_SIGN;          /* 瀵瑰鍧愭爣 */
    ch[1]  = (g_pos_fb_rev + g_pos_err_rev) * CFG_FOC_POS_SIGN;
    ch[2]  = g_pos_fb_rev * CFG_FOC_POS_SIGN;

    /* ch3~ch5 = 50ms 缓存的 dev1~dev3 原始值，不在 1ms 回调里读 SPI */
    ch[3] = (g_spi_raw1 == 0xFFFFU) ? -1.0f : (float)g_spi_raw1;
    ch[4] = (g_spi_raw2 == 0xFFFFU) ? -1.0f : (float)g_spi_raw2;
    ch[5] = (g_spi_raw3 == 0xFFFFU) ? -1.0f : (float)g_spi_raw3;
    ch[7] = 0.0f;
    ch[8] = 0.0f;

    /* ch6 = ABZ 原始计数(0~4095) */
    {
        int32_t abz = g_enc_count % (int32_t)CFG_ENCODER_CPR;
        if (abz < 0) {
            abz += (int32_t)CFG_ENCODER_CPR;
        }
        ch[6] = (float)abz;
    }

    ch[9]  = Foc_CurrentLoop_GetIqRef();
    ch[10] = (float)g_spi_ratio_x1000;   /* 测试：dev1/ABZ 传动比 ×1000 */
    ch[11] = Foc_CurrentLoop_GetIqRefRamped();
    ch[12] = Foc_CurrentLoop_GetIdRefRamped();
    ch[13] = g_fc_enc_elec_deg * 0.0174532925f;   /* 鐢佃搴?rad */
    ch[14] = g_fc_enc_mech_deg * 0.0174532925f;   /* 鏈烘瑙掑害 rad */

    c = g_enc_count % (int32_t)CFG_ENCODER_CPR;
    if (c < 0) {
        c += (int32_t)CFG_ENCODER_CPR;
    }
    ch[15] = (float)c;                            /* 鍦堝唴璁℃暟 */

    /* 銆?026-11-24 閫氶亾璋冩暣銆戝垹鎺夊師 ch16锛圛F 鐢佃搴︼級锛屽悗闈㈤『寤讹細
     *   ch16 = 閫熷害鐜枩鍧?rpm锛堝師 ch17锛?     *   ch17 = 閫熷害鐜疄娴?rpm锛堝師 ch18锛?     *   ch18 = 涓惧崌瑙掞紙搴︼級锛堝師 ch19锛?     *   ch19 = 鍗哥伯绛掑洖杞锛堝害锛夈€愭柊澧炪€?*/
    ch[16] = g_spd_ramp_rpm;
    ch[17] = g_spd_filt_rpm;

    /* ch18 涓惧崌瑙掞細妯℃嫙妯″紡涓嬮厤鍚?input_sim_lift_ramp_tick() 鍙洿鎺ョ湅鍗囬檷銆?     * 鈿?鍚姩椤哄簭锛歏OFA 鍦?boot 绗?11 姝ュ惎鍔ㄣ€佷妇鍗囧璞＄ 14 姝ユ墠鍒濆鍖栵紝
     *   涓棿杩欎笁姝ュ唴瀹氭椂鍣ㄥ凡鍦ㄥ彂甯э紝鐩存帴璋?getter 浼氬懡涓柇瑷€锛圖-14锛夈€?*/
    ch[18] = (g_lift_angle.is_initialized != 0U)
                 ? ((float)lift_angle_get_value(&g_lift_angle) * 0.1f)
                 : 0.0f;

    /* ch19 = tube angle in degrees. 2026-11-30: always output; when
     * g_tube_abs_valid==0 the value is RELATIVE (ABZ increment from axis zero),
     * when ==1 it is ABSOLUTE (power-on SPI seed + ABZ increment). */
    ch[19] = (float)g_tube_abs_x10 * 0.1f;

    foc_vofa_send(ch);
}

/*---------------------------------------------------------------------------
 * 鍒濆鍖? *---------------------------------------------------------------------------*/
int foc_vofa_init(void)
{
    stc_usart_uart_init_t   stcUart;
    stc_dma_init_t          stcDma;
    float32_t               f32BaudErr = 0.0f;
    int32_t                 i32UsartRet;

    if (s_inited != 0u) {
        return 0;
    }

    LL_PERIPH_WE(LL_PERIPH_ALL);

    /* ---- PC13 RX / PH2 TX ---- */
    (void)GPIO_SetFunc(FOC_VOFA_RX_PORT, FOC_VOFA_RX_PIN, FOC_VOFA_RX_FUNC);
    (void)GPIO_SetFunc(FOC_VOFA_TX_PORT, FOC_VOFA_TX_PIN, FOC_VOFA_TX_FUNC);

    /* ---- USART3 8N1锛堟尝鐗圭巼/鍒嗛/杩囬噰鏍峰叏閮ㄧ敱 FOC_VOFA_BAUD_SEL 鍐冲畾锛?---- */
    FCG_Fcg1PeriphClockCmd(FOC_VOFA_FCG_USART, ENABLE);
    (void)USART_UART_StructInit(&stcUart);
    stcUart.u32ClockDiv      = FOC_VOFA_USART_CLK_DIV;
    stcUart.u32Baudrate      = FOC_VOFA_BAUDRATE;
    stcUart.u32OverSampleBit = FOC_VOFA_USART_OVER_SAMPLE;
    i32UsartRet = USART_UART_Init(FOC_VOFA_USART, &stcUart, &f32BaudErr);

    /* ---- 娉㈢壒鐜囪嚜妫€锛氭牳瀵?BRR 鏄惁鐪熸寜閰嶇疆琛ㄥ啓杩涘幓浜?----
     * 涓轰粈涔堝繀椤绘煡锛歨c32_ll_usart.c:1622 鐨?USART_SetBaudrate 鏄?     *     if (LL_OK == i32Ret) { 鍐?BRR; }
     * 涓€鏃?UART_CalculateDivFraction 杩斿洖澶辫触锛圔RR 鍒嗘暟 > 0x7F 鎴栨暣鏁?> 0xFF锛?     * 渚嬪 500000 @ DIV1+8x 闇€瑕佸垎鏁?128锛夛紝BRR **瀹屽叏涓嶅啓**锛屼繚鎸佸浣嶅€?0锛?     * 浣?USART_UART_Init 浠嶈繑鍥為敊璇爜鑰屽凡锛屽璁剧収鏍疯兘鐢?鈥斺€?缁撴灉灏辨槸
     * "甯у湪鍙戙€丏MA 鍦ㄨ窇銆佷笂浣嶆満鍏ㄦ槸涔辩爜"锛屼笖娌℃湁浠讳綍鎶ラ敊銆?     * 杩欓噷鎶婂疄閰嶅€间笌閰嶇疆琛ㄩ噷鐨勬湡鏈涘€兼瘮瀵癸紝涓€娆℃毚闇查棶棰樸€?*/
    s_baud_ok = ((i32UsartRet == LL_OK) &&
                 ((FOC_VOFA_USART->BRR & 0x0000FFFFUL) == FOC_VOFA_BRR_EXPECT))
                ? 1u : 0u;

    /* ---- DMA2 CH0锛欰OS 鐢?USART3_TI 瑙﹀彂 ---- */
    FCG_Fcg0PeriphClockCmd(FOC_VOFA_DMA_FCG, ENABLE);
    FCG_Fcg0PeriphClockCmd(FCG0_PERIPH_AOS, ENABLE);

    (void)DMA_StructInit(&stcDma);
    stcDma.u32IntEn       = DMA_INT_ENABLE;
    stcDma.u32BlockSize   = 1UL;
    stcDma.u32TransCount  = 1UL;
    stcDma.u32DataWidth   = DMA_DATAWIDTH_8BIT;
    /* 璧峰鍦板潃鎸囧悜鏁村抚棣栧瓧鑺傦細姣忔鍙戦€侀兘浼氱敤 DMA_SetSrcAddr 閲嶈锛?     * 杩欓噷鐨勫垵鍊煎彧鏄负浜嗗垵濮嬪寲鍚庡瘎瀛樺櫒鐨勫€兼湁鎰忎箟锛堝榻愬叏 DMA 妯″紡锛夈€?*/
    stcDma.u32SrcAddr     = (uint32_t)&s_tx_buf[0];
    stcDma.u32DestAddr    = (uint32_t)(&FOC_VOFA_USART->DR);
    stcDma.u32SrcAddrInc  = DMA_SRC_ADDR_INC;
    stcDma.u32DestAddrInc = DMA_DEST_ADDR_FIX;
    (void)DMA_Init(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_CH, &stcDma);

    AOS_SetTriggerEventSrc(FOC_VOFA_DMA_AOS, FOC_VOFA_DMA_AOS_EVT);

    /* ---- DMA2 CH0锛氬彧杞 TC 鏍囧織锛屼笉鐢ㄤ紶杈撳畬鎴愪腑鏂?----
     * 鍙傝€冨伐绋嬪湪涓柇閲岃皟 DMA_ChCmd(DISABLE)锛屼絾 DDL 鐨?DMA_ChCmd 鍐呴儴
     * 鏈夎法閫氶亾鍏变韩鐨勯潤鎬佺姸鎬侊紝涓柇閲嶅叆鏃跺彲鑳介潤榛樺け璐ャ€?     * 杩欓噷鎶婃墍鏈?DMA 鎿嶄綔鏀舵暃鍒?1ms timer 绾跨▼锛屽崟涓婁笅鏂囥€?     * 閫氶亾绾т腑鏂紙CHCTL.IE锛変繚鎸佸叧闂紝閬垮厤 DMA2_TC0 涓柇鎶㈠崰 FOC 鐢垫祦鐜€?*/
    DMA_Cmd(FOC_VOFA_DMA_UNIT, ENABLE);
    DMA_TransCompleteIntCmd(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_TC_INT, DISABLE);
    (void)DMA_ChCmd(FOC_VOFA_DMA_UNIT, FOC_VOFA_DMA_CH, DISABLE);

    /* 鍒濆鍖栨椂 TX 淇濇寔鍏抽棴銆傝繖鏄叏 DMA 妯″紡鐨勫墠鎻愶細
     * 姣忓抚闈?鍏抽棴鎬?鈫?鎵撳紑"杩欎釜鍔ㄤ綔浜х敓绗竴涓?TI 浜嬩欢鏉ュ惎鍔?DMA銆?     * 鑻ヨ繖閲屾垨杩愯涓妸 TX 甯稿紑锛岄€氶亾涓€浣胯兘灏变細鎶婃暣甯х亴杩?1 瀛楄妭娣辩殑 DR銆?*/
    USART_FuncCmd(FOC_VOFA_USART, USART_TX, DISABLE);

    LL_PERIPH_WP(LL_PERIPH_ALL);

    s_enabled      = 1u;
    s_busy         = 0u;
    s_busy_ms      = 0u;
    s_test_pending = 0u;
    s_inited       = 1u;

    /* 【2026-12-02】改成独立线程：不再依赖 timer 线程调度。
     * 旧实现是 RT_TIMER_FLAG_SOFT_TIMER，一旦 timer 线程被业务饿死，
     * VOFA 就整段停发，与"全局可发"的目标冲突。 */
    if (rt_thread_init(&s_vofa_thread, "vofa",
                       foc_vofa_thread_entry, RT_NULL,
                       &s_vofa_stack[0], sizeof(s_vofa_stack),
                       FOC_VOFA_THREAD_PRIO, 10) != RT_EOK) {
        rt_kprintf("[VOFA] thread init FAILED\r\n");
        s_inited = 0u;
        return -1;
    }
    rt_thread_startup(&s_vofa_thread);

    /* 鎵撳嵃 BRR/PR 瀹為厤鍊硷紝渚夸簬鏍稿娉㈢壒鐜囨槸鍚︾湡鐨勫啓杩涘瘎瀛樺櫒 */
    rt_kprintf("[VOFA] USART3 PC13(RX)/PH2(TX) %lu bps, %uch JustFloat, %d ms\r\n",
               (unsigned long)FOC_VOFA_BAUDRATE,
               (unsigned)FOC_VOFA_CH_NUM,
               (int)FOC_VOFA_PERIOD_MS);
    rt_kprintf("[VOFA] sel=%d div=%lu ov=%s baud_ok=%u usart_rc=%ld err_x100=%ld\r\n",
               (int)FOC_VOFA_BAUD_SEL,
               (unsigned long)FOC_VOFA_USART_CLK_DIV,
               (FOC_VOFA_USART_OVER_SAMPLE == USART_OVER_SAMPLE_8BIT) ? "8x" : "16x",
               (unsigned)s_baud_ok,
               (long)i32UsartRet,
               (long)(f32BaudErr * 100.0f));
    rt_kprintf("[VOFA] BRR=0x%08lX (expect 0x%08lX) PR=0x%08lX dma=full-frame\r\n",
               (unsigned long)FOC_VOFA_USART->BRR,
               (unsigned long)FOC_VOFA_BRR_EXPECT,
               (unsigned long)FOC_VOFA_USART->PR);

    /* 鑷澶辫触灏卞ぇ澹板枈鍑烘潵锛氳繖绉嶆儏鍐垫尝褰竴瀹氫笉瀵癸紝鍒浜哄幓鐚滅‖浠?*/
    if (s_baud_ok == 0u) {
        rt_kprintf("[VOFA] *** BAUD CONFIG FAILED: BRR not programmed ***\r\n");
        rt_kprintf("[VOFA] 1) check PCLK1 is still 100MHz in board.c\r\n");
        rt_kprintf("[VOFA] 2) check FOC_VOFA_BAUD_SEL matches table in foc_vofa.h\r\n");
    }
    return 0;
}

void foc_vofa_set_enable(uint8_t en)
{
    s_enabled = (en != 0u) ? 1u : 0u;
}

uint8_t foc_vofa_is_enabled(void)
{
    return s_enabled;
}

uint8_t foc_vofa_is_busy(void)
{
    return s_busy;
}

/*---------------------------------------------------------------------------
 * msh锛歵_vofa [0|1|test]
 *---------------------------------------------------------------------------*/
static void cmd_t_vofa(int argc, char **argv)
{
    if (argc >= 2) {
        if ((argv[1][0] == '0') && (argv[1][1] == '\0')) {
            foc_vofa_set_enable(0u);
        } else if ((argv[1][0] == '1') && (argv[1][1] == '\0')) {
            foc_vofa_set_enable(1u);
        } else if ((argv[1][0] == 't') && (argv[1][1] == 'e') &&
                   (argv[1][2] == 's') && (argv[1][3] == 't') &&
                   (argv[1][4] == '\0')) {
            s_test_pending = 1u;   /* 鐢?1ms 瀹氭椂鍣ㄧ嚎绋嬪疄闄呭彂閫?*/
            rt_kprintf("[VOFA] test frame queued (0..%u)\r\n",
                       (unsigned)(FOC_VOFA_CH_NUM - 1u));
        } else {
            rt_kprintf("usage: t_vofa [0|1|test]\r\n");
            return;
        }
    }

    rt_kprintf("[VOFA] inited=%u enabled=%u busy=%u baud=%lu sel=%d baud_ok=%u period=%d ms ch=%u\r\n",
               (unsigned)s_inited,
               (unsigned)s_enabled,
               (unsigned)s_busy,
               (unsigned long)FOC_VOFA_BAUDRATE,
               (int)FOC_VOFA_BAUD_SEL,
               (unsigned)s_baud_ok,
               (int)FOC_VOFA_PERIOD_MS,
               (unsigned)FOC_VOFA_CH_NUM);
    rt_kprintf("[VOFA] tx frames=%lu done=%lu timeout=%lu cnt_rc=%ld ch_rc=%ld\r\n",
               (unsigned long)s_tx_frames,
               (unsigned long)s_tx_done,
               (unsigned long)s_tx_timeout,
               (long)s_cnt_rc,
               (long)s_ch_rc);
    rt_kprintf("[VOFA] TC=%u ch_en=%u tx=%u\r\n",
               (unsigned)DMA_GetTransCompleteStatus(FOC_VOFA_DMA_UNIT,
                                                    FOC_VOFA_DMA_TC_FLAG),
               (unsigned)((FOC_VOFA_DMA_UNIT->CHEN >> FOC_VOFA_DMA_CH) & 1U),
               (unsigned)((FOC_VOFA_USART->CR1 & USART_CR1_TE) ? 1U : 0U));
    rt_kprintf("[VOFA] USART CR1=0x%08lX CR3=0x%08lX SR=0x%08lX BRR=0x%08lX\r\n",
               (unsigned long)FOC_VOFA_USART->CR1,
               (unsigned long)FOC_VOFA_USART->CR3,
               (unsigned long)FOC_VOFA_USART->SR,
               (unsigned long)FOC_VOFA_USART->BRR);
    rt_kprintf("[VOFA] DMA EN=%lu CHEN=0x%08lX SAR=0x%08lX DTCTL=0x%08lX AOS=0x%08lX\r\n",
               (unsigned long)FOC_VOFA_DMA_UNIT->EN,
               (unsigned long)FOC_VOFA_DMA_UNIT->CHEN,
               (unsigned long)FOC_VOFA_DMA_UNIT->SAR0,
               (unsigned long)FOC_VOFA_DMA_UNIT->DTCTL0,
               (unsigned long)(*(volatile uint32_t *)FOC_VOFA_DMA_AOS));
}
MSH_CMD_EXPORT_ALIAS(cmd_t_vofa, t_vofa, VOFA status / on / off / test);
MSH_CMD_EXPORT_ALIAS(cmd_t_vofa, vofa,   VOFA status / on / off / test);

#else  /* FOC_VOFA_ENABLE */

int foc_vofa_init(void) { return 0; }
void foc_vofa_set_enable(uint8_t en) { (void)en; }
uint8_t foc_vofa_is_enabled(void) { return 0u; }
uint8_t foc_vofa_is_busy(void) { return 0u; }

#endif /* FOC_VOFA_ENABLE */

