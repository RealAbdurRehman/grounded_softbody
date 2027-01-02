#pragma once

#include <cstring>

// Four numbers worked on together
typedef float Float4 __attribute__((vector_size(16)));

// Reads four numbers in a row
inline Float4 load4(const float *from) {
	Float4 values;
	std::memcpy(&values, from, sizeof values);

	return values;
}

inline Float4 square_root(Float4 values) {
	return __builtin_elementwise_sqrt(values);
}

inline Float4 absolute(Float4 values) {
	return __builtin_elementwise_abs(values);
}

// The smaller of each pair
inline Float4 lowest_of(Float4 a, Float4 b) {
	return b < a ? b : a;
}

// Swaps rows and columns
inline void transpose(Float4 &a, Float4 &b, Float4 &c, Float4 &d) {
	const Float4 low_ab = __builtin_shufflevector(a, b, 0, 4, 1, 5);
	const Float4 low_cd = __builtin_shufflevector(c, d, 0, 4, 1, 5);

	const Float4 high_ab = __builtin_shufflevector(a, b, 2, 6, 3, 7);
	const Float4 high_cd = __builtin_shufflevector(c, d, 2, 6, 3, 7);

	a = __builtin_shufflevector(low_ab, low_cd, 0, 1, 4, 5);
	b = __builtin_shufflevector(low_ab, low_cd, 2, 3, 6, 7);

	c = __builtin_shufflevector(high_ab, high_cd, 0, 1, 4, 5);
	d = __builtin_shufflevector(high_ab, high_cd, 2, 3, 6, 7);
}
