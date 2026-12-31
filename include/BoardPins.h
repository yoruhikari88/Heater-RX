#pragma once
namespace board {
constexpr int TftDc=2, TftRst=4, TftCs=5, TftSclk=18, TftMosi=23, SpiMiso=19;
constexpr int Can1Tx=21,Can1Rx=22,McpInt=34;
#ifdef HEATER_L9637_35_27
constexpr int WBusRx=35,WBusTx=27,McpCs=14;
#else
constexpr int WBusRx=16,WBusTx=17,McpCs=27;
#endif
static_assert(WBusRx!=WBusTx&&WBusTx<34&&McpCs!=WBusTx&&McpCs!=WBusRx,"K-Line GPIO conflict");
constexpr int SdCs=13;
constexpr int BtnUp=32, BtnDown=33, BtnOk=25, BtnBack=26;
}
