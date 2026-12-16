/**
 * @file ThreadSafe.h
 * @brief Spinlock-protected template wrapper for atomic cross-core variable access in FreeRTOS.
 */

#pragma once
#include <freertos/FreeRTOS.h>

/**
 * @class ThreadSafe
 * @brief Wraps a value with a dedicated FreeRTOS portMUX_TYPE spinlock for thread-safe reads and writes.
 *
 * Overloads assignment and implicit conversion operators so wrapped fields can be accessed like
 * standard variables while preventing data races and tearing across ESP32 cores.
 *
 * @tparam T Value type stored inside the wrapper (must be default-constructible and copyable).
 */
template <typename T>
class ThreadSafe {
  private:
    T _value;                                                ///< Protected underlying value.
    mutable portMUX_TYPE _lock = portMUX_INITIALIZER_UNLOCKED; ///< FreeRTOS spinlock guarding _value.

  public:
    /**
     * @brief Default-constructs the wrapper and value-initializes the stored object.
     */
    ThreadSafe() : _value(T{}) {}

    /**
     * @brief Constructs the wrapper with an explicit initial value.
     *
     * @param initial_value Initial value stored inside the wrapper.
     */
    ThreadSafe(T initial_value) : _value(initial_value) {}

    /**
     * @brief Atomically assigns a new value under the internal spinlock.
     *
     * @param new_value Value to write.
     * @return Reference to this ThreadSafe instance.
     */
    ThreadSafe& operator=(const T& new_value) {
        portENTER_CRITICAL(&_lock);
        _value = new_value;
        portEXIT_CRITICAL(&_lock);
        return *this;
    }

    /**
     * @brief Atomically reads and returns a copy of the stored value under the internal spinlock.
     *
     * @return Copy of the current value.
     */
    operator T() const {
        portENTER_CRITICAL(&_lock);
        T copy = _value;
        portEXIT_CRITICAL(&_lock);
        return copy;
    }

    /**
     * @brief Explicitly writes a new value in a thread-safe manner.
     *
     * @param new_value Value to store.
     */
    void set(const T& new_value) { *this = new_value; }

    /**
     * @brief Explicitly reads and returns a thread-safe copy of the stored value.
     *
     * @return Copy of the current value.
     */
    T get() const { return static_cast<T>(*this); }
};
