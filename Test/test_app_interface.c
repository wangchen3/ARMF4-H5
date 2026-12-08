#include "app.h"

/* 编译期接口检查：确保共享业务入口签名稳定。 */
void KSFirey_TestAppInterface(void)
{
	App_Run();
	App_OnTick10ms();
	App_OnExtiPacket(10u);
}
