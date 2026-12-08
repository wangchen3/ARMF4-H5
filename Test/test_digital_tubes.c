#include <assert.h>
#include <stdint.h>
#include "digital_tubes.h"

int main(void)
{
	/* 未到500ms必须保持相位，到达500ms必须翻转，形成500ms亮/500ms灭周期。 */
	assert(KS_DigitalTubesNextErrorPhase(0u, 499u) == 0u);
	assert(KS_DigitalTubesNextErrorPhase(0u, 500u) == 1u);
	assert(KS_DigitalTubesNextErrorPhase(1u, 500u) == 0u);
	return 0;
}
