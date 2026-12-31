/* eqf.c's only dependency on util.c, so the whole file need not be linked. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

bool v_finite(const float *v, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		uint32_t bits;
		memcpy(&bits, &v[i], sizeof(bits));
		if ((bits & 0x7F800000u) == 0x7F800000u) {
			return false;
		}
	}
	return true;
}
