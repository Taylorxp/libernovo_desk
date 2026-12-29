"""Run real BSP resource owners with mocked UART/GPIO/ADC SDK calls (not hardware)."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BSP = ROOT / "components/bsp"
UART = """
#pragma once
#include <stdint.h>
#include <stddef.h>
typedef int uart_port_t;
enum {UART_NUM_1=1,UART_NUM_2=2,UART_NUM_MAX=3,UART_PIN_NO_CHANGE=-1,
UART_DATA_8_BITS=8,UART_PARITY_DISABLE=0,UART_STOP_BITS_1=1,UART_HW_FLOWCTRL_DISABLE=0,UART_SCLK_DEFAULT=0};
#define ESP_OK 0
typedef struct {int baud_rate,data_bits,parity,stop_bits,flow_ctrl,source_clk;} uart_config_t;
int uart_driver_install(int,int,int,int,void*,int);
int uart_param_config(int,const uart_config_t*);
int uart_set_pin(int,int,int,int,int);
int uart_driver_delete(int);
int uart_write_bytes(int,const void*,size_t);
int uart_read_bytes(int,void*,size_t,int);
int uart_flush_input(int);
int uart_wait_tx_done(int,int);
"""
GPIO = """
#pragma once
#include <stdint.h>
#define ESP_OK 0
enum {GPIO_MODE_OUTPUT=1,GPIO_MODE_INPUT,GPIO_MODE_INPUT_OUTPUT_OD,GPIO_MODE_OUTPUT_OD,
GPIO_PULLUP_DISABLE=0,GPIO_PULLUP_ENABLE=1,GPIO_PULLDOWN_DISABLE=0,GPIO_INTR_DISABLE=0};
typedef struct {uint64_t pin_bit_mask;int mode,pull_up_en,pull_down_en,intr_type;} gpio_config_t;
int gpio_config(const gpio_config_t*);
int gpio_set_level(int,int);
int gpio_get_level(int);
int gpio_reset_pin(int);
"""
ADC = """
#pragma once
#define ESP_OK 0
typedef void* adc_oneshot_unit_handle_t;
typedef int adc_channel_t;
enum {ADC_CHANNEL_5=5,ADC_CHANNEL_4=4,ADC_UNIT_2=2,ADC_ULP_MODE_DISABLE=0,ADC_ATTEN_DB_12=12,ADC_BITWIDTH_12=12};
typedef struct {int unit_id,ulp_mode;} adc_oneshot_unit_init_cfg_t;
typedef struct {int atten,bitwidth;} adc_oneshot_chan_cfg_t;
int adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t*,adc_oneshot_unit_handle_t*);
int adc_oneshot_config_channel(adc_oneshot_unit_handle_t,int,const adc_oneshot_chan_cfg_t*);
int adc_oneshot_del_unit(adc_oneshot_unit_handle_t);
int adc_oneshot_read(adc_oneshot_unit_handle_t,int,int*);
"""
HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include "bsp_desk.h"
#include "bsp_tray.h"
#include "bsp_pressure_film.h"
#include "device_adapters.h"
#include "bsp_platform.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
static bool owned[3], adc, bad_param, bad_delete, bad_adc_config,bad_adc_delete;
static bool platform_trace;
static uint64_t bridge_attempts;
static unsigned platform_uarts;
#define BRIDGE_MASK ((UINT64_C(1)<<9)|(UINT64_C(1)<<10)|(UINT64_C(1)<<46)|(UINT64_C(1)<<3)|(UINT64_C(1)<<13)|(UINT64_C(1)<<14)|(UINT64_C(1)<<12))
static int pin[49], fault_pin=1, fail_gpio=-1, attempts[49], delays[8], ndelay, adc_mode, samples[6];
int uart_driver_install(int p,int r,int t,int q,void *ptr,int flags){
    assert(!owned[p]&&r==512&&t==256&&q==0&&!ptr&&flags==0);
    if(platform_trace){
        assert(bridge_attempts==BRIDGE_MASK && !pin[9] && !pin[10] && !pin[46] && !pin[3] && !pin[13] && !pin[14]);
        ++platform_uarts;
    }
    owned[p]=true;return 0;}
int uart_param_config(int p,const uart_config_t *c){assert(owned[p]&&c->baud_rate==(p==1?9600:115200)&&c->data_bits==8);return bad_param?-1:0;}
int uart_set_pin(int p,int tx,int rx,int r,int c){assert(owned[p]&&tx==(p==1?17:47)&&rx==(p==1?18:48)&&r==-1&&c==-1);return 0;}
int uart_driver_delete(int p){assert(owned[p]);if(bad_delete)return -1;owned[p]=false;return 0;}
int uart_write_bytes(int p,const void *buf,size_t n){assert(owned[p]&&buf);return (int)n;}
int uart_read_bytes(int p,void *buf,size_t n,int ticks){assert(owned[p]&&buf&&n&&!ticks);return 0;}
int uart_flush_input(int p){assert(owned[p]);return 0;}
int uart_wait_tx_done(int p,int ticks){assert(owned[p]&&ticks==10);return 0;}
int gpio_config(const gpio_config_t *c){for(int i=0;i<49;i++)if(c->pin_bit_mask==(UINT64_C(1)<<i)){++attempts[i];if(platform_trace && (c->pin_bit_mask&BRIDGE_MASK)){assert(!platform_uarts);bridge_attempts|=c->pin_bit_mask;}return i==fail_gpio?-1:0;}assert(0);return -1;}
int gpio_set_level(int p,int v){pin[p]=v;return 0;}
int gpio_get_level(int p){return p==12?fault_pin:pin[p];}
int gpio_reset_pin(int p){(void)p;return 0;}
void vTaskDelay(int t){assert(ndelay<8);delays[ndelay++]=t;}
int adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t*c,adc_oneshot_unit_handle_t*h){assert(!adc&&c->unit_id==2);if(platform_trace)assert(bridge_attempts==BRIDGE_MASK && platform_uarts==2);adc=true;*h=&adc;return 0;}
int adc_oneshot_config_channel(adc_oneshot_unit_handle_t h,int ch,const adc_oneshot_chan_cfg_t*c){assert(h==&adc&&adc&&c->atten==12&&c->bitwidth==12);return bad_adc_config&&ch==4?-1:0;}
int adc_oneshot_del_unit(adc_oneshot_unit_handle_t h){assert(h==&adc&&adc);if(bad_adc_delete)return -1;adc=false;return 0;}
int adc_oneshot_read(adc_oneshot_unit_handle_t h,int ch,int*v){assert(h==&adc&&adc);int n=samples[ch]++;if(adc_mode==1&&ch==5){*v=4095;return 0;}if(adc_mode==2&&ch==5&&n<2)return -1;*v=100+n%32;return 0;}
int main(void){
    uint8_t byte=1;
    bad_param=true;bad_delete=true;assert(!bsp_desk_init()&&owned[1]);assert(!bsp_desk_write(&byte,1));
    assert(!bsp_desk_init());bad_param=false;bad_delete=false;assert(bsp_desk_init());assert(bsp_desk_init());
    assert(bsp_desk_write(&byte,1));bsp_desk_deinit();assert(!owned[1]);assert(bsp_desk_init());bsp_desk_deinit();
    bool active;assert(!bsp_tray_limit_active(&active)&&bsp_tray_limit_active_from_isr());assert(bsp_tray_limit_init());
    pin[41]=1;assert(bsp_tray_limit_active(&active)&&!active);bsp_tray_limit_deinit();assert(bsp_tray_limit_init());
    fail_gpio=9;assert(!bsp_tray_bridge_safe()&&attempts[14]&&attempts[12]);
    assert(!bsp_tray_m0603b223_init()&&!owned[2]&&!pin[13]&&!pin[14]);fail_gpio=-1;
    fault_pin=0;assert(!bsp_tray_m0603b223_init()&&!owned[2]&&!pin[9]);assert(ndelay==1&&delays[0]==1);
    fault_pin=1;assert(bsp_tray_m0603b223_init()&&pin[9]&&ndelay==3&&delays[1]==1&&delays[2]==100);
    assert(bsp_tray_m0603b223_write(&byte,1)&&bsp_tray_m0603b223_wait_tx_done(10));
    bsp_tray_m0603b223_deinit();assert(!owned[2]&&!pin[9]&&!pin[13]&&!pin[14]);
    assert(bsp_tray_m0603b223_init());bsp_tray_m0603b223_deinit();
    bad_adc_config=true;bad_adc_delete=true;assert(!bsp_pressure_film_init()&&adc);assert(!bsp_pressure_film_init());
    bad_adc_config=false;bad_adc_delete=false;assert(bsp_pressure_film_init());pressure_sample_t s;
    assert(pressure_device_read(&s)&&s.raw_a==116&&s.raw_b==116&&s.valid_mask==3&&samples[4]==32&&samples[5]==32);
    adc_mode=1;assert(!pressure_device_read(&s)&&s.raw_a==4095&&s.saturated_mask==1&&s.valid_mask==2);
    samples[5]=0;adc_mode=2;assert(!pressure_device_read(&s)&&s.raw_a==-1&&s.valid_mask==2);
    bsp_pressure_film_deinit();assert(!adc&&!pressure_device_read(&s));assert(bsp_pressure_film_init());bsp_pressure_film_deinit();
    for(unsigned failed=0;failed<2;++failed){
        /* Fresh resources, all bridge outputs except the injected failing pin start high in fake SDK. */
        bsp_tray_limit_deinit();
        fail_gpio=failed?9:-1;
        for(unsigned i=0;i<49;++i)if((BRIDGE_MASK&(UINT64_C(1)<<i))&&i!=12)pin[i]=(int)i!=fail_gpio;
        platform_trace=true;bridge_attempts=0;platform_uarts=0;
        const bsp_platform_init_result_t result=bsp_platform_init();
        platform_trace=false;
        assert(bridge_attempts==BRIDGE_MASK && platform_uarts==2);
        assert(result.desk_uart&&result.tray_uart&&result.limit_gpio&&result.pressure_adc&&result.tray_bridge==!failed);
        assert(!pin[9]&&!pin[13]&&!pin[14]);
        fail_gpio=-1;bsp_tray_m0603b223_deinit();bsp_desk_deinit();bsp_pressure_film_deinit();
    }
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="od2-bsp-") as folder:
    t=Path(folder)
    for name, source in {"driver/uart.h":UART,"driver/gpio.h":GPIO,"esp_adc/adc_oneshot.h":ADC,
        "freertos/FreeRTOS.h":"#pragma once\n#define pdMS_TO_TICKS(x) (x)\n",
        "freertos/task.h":"#pragma once\nvoid vTaskDelay(int);\n",
        "app_log.h":"#pragma once\n#define APP_LOGI(tag,...) ((void)(tag))\n#define APP_LOGW(tag,...) ((void)(tag))\n#define APP_LOGE(tag,...) ((void)(tag))\n",
        "h.c":HARNESS}.items():
        f=t/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text(source,encoding="utf-8")
    cc=shutil.which("gcc") or shutil.which("clang")
    assert cc
    files=["bsp_gpio","bsp_uart","bsp_desk","bsp_tray_limit","bsp_tray_m0603b223","bsp_pressure_film","bsp_platform"]
    exe=t/"bsp.exe"
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",f"-I{t}",f"-I{BSP/'include'}",f"-I{BSP/'src'}",f"-I{ROOT/'components/hardware/device/include'}",f"-I{ROOT/'components/common/contracts/include'}",str(t/"h.c"),str(ROOT/"components/hardware/device/pressure_device.c"),*[str(BSP/"src"/(name+".c")) for name in files],"-o",str(exe)],check=True,timeout=45)
    subprocess.run([str(exe)],check=True,timeout=10)
print("PASS: real BSP UART cleanup retry; limit fail-closed; bridge fault/retry and delays; ADC cleanup, trim and saturation; independent boot status; bridge safe attempt before UART/ADC in normal and GPIO-failed preflight.")
