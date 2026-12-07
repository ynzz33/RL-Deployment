#pragma once
#include <cstddef>
#include <type_traits>
// C++17 aggregate/array assignment used only while initializing parameter
// descriptors. No changed arithmetic in the control equations.
template<class T> static void Assign_Board_Parameter(T&to,const T&from){
    if constexpr(std::is_array_v<T>){for(std::size_t i=0;i<std::extent_v<T>;++i)Assign_Board_Parameter(to[i],from[i]);}
    else to=from;
}
