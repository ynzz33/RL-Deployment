#pragma once
#include <cstddef>
#include <type_traits>

// 用于参数描述结构的聚合/数组初始化，不参与控制公式计算。
template <class T> static void Assign_Board_Parameter(T& to, const T& from) {
    if constexpr (std::is_array_v<T>) {
        for (std::size_t i = 0; i < std::extent_v<T>; ++i)
            Assign_Board_Parameter(to[i], from[i]);
    } else
        to = from;
}
