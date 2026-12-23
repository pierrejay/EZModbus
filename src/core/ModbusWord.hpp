#pragma once

#include "core/ModbusCore.h"
#include <cstdlib>
#include <memory>
#include <type_traits>

namespace Modbus {

// Position among the complete Words touched by one request. Gaps are not Words.
struct RequestInfo {
    uint16_t startAddr, regCount;
    uint16_t wordIndex, wordCount;
    uint8_t fc, slaveId;
    bool gaps, broadcast;

    bool isFirst() const { return wordIndex == 0; }
    bool isLast() const { return wordIndex + 1 == wordCount; }
    bool isSingle() const { return wordCount == 1; }
    bool hasGaps() const { return gaps; }
    bool isBroadcast() const { return broadcast; }
    FunctionCode functionCode() const { return static_cast<FunctionCode>(fc); }
};

struct Word;
using ReadWordHandler = ExceptionCode (*)(const Word&, uint16_t*, const RequestInfo&);
using WriteWordHandler = ExceptionCode (*)(const Word&, const uint16_t*, const RequestInfo&);

// Handlers borrow nbRegs elements for this call only. Bit handlers use one
// uint16_t per bit. A null write handler makes the whole Word read-only.
struct Word {
    RegisterType type : 8;
    uint8_t nbRegs;
    uint16_t startAddr;
    ReadWordHandler read;
    WriteWordHandler write;
    void* userCtx;

    // Keep address before width at the call site. Reject an oversized width
    // during table validation instead of truncating it to a valid smaller one.
    constexpr Word(RegisterType t, uint16_t address, uint16_t width,
                   ReadWordHandler r, WriteWordHandler w = nullptr, void* ctx = nullptr)
        : type(t), nbRegs(width <= UINT8_MAX ? width : 0), startAddr(address),
          read(r), write(w), userCtx(ctx) {}

    constexpr Word() : Word(NULL_RT, 0, 0, nullptr) {}

    // Select the scalar callbacks before erasing the context type.
    constexpr Word(RegisterType t, uint16_t address, std::atomic<uint16_t>& cell)
        : Word(t, address, t == INPUT_REGISTER || t == HOLDING_REGISTER ? 1 : 0,
               load<uint16_t>, t == HOLDING_REGISTER ? store<uint16_t> : nullptr, &cell) {}
    constexpr Word(RegisterType t, uint16_t address, std::atomic<bool>& cell)
        : Word(t, address, t == DISCRETE_INPUT || t == COIL ? 1 : 0,
               load<bool>, t == COIL ? store<bool> : nullptr, &cell) {}

    template<class T> T* ctx() const { return static_cast<T*>(userCtx); }
    constexpr uint32_t end() const { return uint32_t(startAddr) + nbRegs; }

private:
    template<class T>
    static ExceptionCode load(const Word& w, uint16_t* out, const RequestInfo&) {
        *out = w.ctx<std::atomic<T>>()->load(std::memory_order_acquire);
        return NULL_EXCEPTION;
    }
    template<class T>
    static ExceptionCode store(const Word& w, const uint16_t* in, const RequestInfo&) {
        w.ctx<std::atomic<T>>()->store(static_cast<T>(*in), std::memory_order_release);
        return NULL_EXCEPTION;
    }
};

static_assert(sizeof(void*) != 4 || sizeof(Word) == 16);
static_assert(sizeof(RequestInfo) == 12);

enum class ServerResult {
    SUCCESS, ERR_WORD_INVALID, ERR_WORD_UNSORTED, ERR_WORD_OVERLAP, ERR_WORD_EMPTY,
    ERR_WORD_OVERFLOW, ERR_WORD_FROZEN, ERR_NO_MEMORY, ERR_BUSY, ERR_INIT_FAILED
};

inline constexpr uint8_t MAX_BIT_WORD_SIZE = 16;

constexpr bool validWord(const Word& w) {
    if (!isValid(w.type) || !w.nbRegs || !w.read || w.end() > 65536u) return false;
    if ((w.type == INPUT_REGISTER || w.type == DISCRETE_INPUT) && w.write) return false;
    if (w.type == COIL || w.type == DISCRETE_INPUT) return w.nbRegs <= MAX_BIT_WORD_SIZE;
    return w.nbRegs <= (w.write ? MAX_REGISTERS_WRITE : MAX_REGISTERS_READ);
}

constexpr bool wordBefore(const Word& a, const Word& b) {
    return a.type != b.type ? a.type < b.type : a.startAddr < b.startAddr;
}

struct WordTable {
    const Word* data;
    size_t size;

    constexpr ServerResult validate() const {
        if (!data || !size) return ServerResult::ERR_WORD_EMPTY;
        for (size_t i = 0; i < size; ++i) {
            if (!validWord(data[i])) return ServerResult::ERR_WORD_INVALID;
            if (!i) continue;
            const Word& prev = data[i - 1];
            if (wordBefore(data[i], prev)) return ServerResult::ERR_WORD_UNSORTED;
            if (prev.type == data[i].type && prev.end() > data[i].startAddr) return ServerResult::ERR_WORD_OVERLAP;
        }
        return ServerResult::SUCCESS;
    }
};

template<size_t N>
constexpr bool isValidWordTable(const Word (&words)[N]) {
    return WordTable{words, N}.validate() == ServerResult::SUCCESS;
}

// Only the storage depends on N. All construction and validation use one path.
class WordStoreBase {
public:
    WordStoreBase(const WordStoreBase&) = delete;
    WordStoreBase& operator=(const WordStoreBase&) = delete;

    [[nodiscard]] ServerResult add(const Word& word) {
        if (frozen) return ServerResult::ERR_WORD_FROZEN;
        if (!capacity) return ServerResult::ERR_WORD_OVERFLOW;
        if (!words) return ServerResult::ERR_NO_MEMORY;
        if (!validWord(word)) return ServerResult::ERR_WORD_INVALID;
        if (count == capacity) return ServerResult::ERR_WORD_OVERFLOW;
        words[count++] = word;
        return ServerResult::SUCCESS;
    }

    [[nodiscard]] ServerResult freeze() {
        if (frozen) return ServerResult::SUCCESS;
        if (!capacity) return ServerResult::ERR_WORD_EMPTY;
        if (!words) return ServerResult::ERR_NO_MEMORY;
        sortWords(words, words + count);
        const auto result = WordTable{words, count}.validate();
        frozen = result == ServerResult::SUCCESS;
        return result;
    }

    WordTable table() const & { return frozen ? WordTable{words, count} : WordTable{nullptr, 0}; }
    WordTable table() const && = delete;

protected:
    WordStoreBase(Word* storage, size_t capacity) : words(storage), capacity(capacity) {}
    ~WordStoreBase() = default;

private:
    // Only builder construction references std::sort. A firmware using
    // fixed tables alone can then discard the entire sort implementation.
    void (*const sortWords)(Word*, Word*) = [](Word* first, Word* last) {
        std::sort(first, last, wordBefore);
    };
    Word* const words;
    const size_t capacity;
    size_t count = 0;
    bool frozen = false;
};

template<size_t N>
class WordStore final : public WordStoreBase {
    Word storage[N];
public:
    WordStore() : WordStoreBase(storage, N) {}
};

template<>
class WordStore<0> final : public WordStoreBase {
    // With exceptions disabled, some ESP-IDF toolchains abort even for
    // nothrow new. Use the heap directly so a failed allocation is reportable.
    static_assert(std::is_trivially_destructible_v<Word>);
    struct Free {
        void operator()(Word* buffer) const { std::free(buffer); }
    };
    std::unique_ptr<Word, Free> storage;

    WordStore(Word* buffer, size_t n) : WordStoreBase(buffer, n), storage(buffer) {
        if (buffer) std::uninitialized_default_construct_n(buffer, n);
    }
public:
    explicit WordStore(size_t n)
        : WordStore(n && n <= SIZE_MAX / sizeof(Word)
                    ? static_cast<Word*>(std::malloc(n * sizeof(Word))) : nullptr, n) {}
};
WordStore(size_t) -> WordStore<0>;

} // namespace Modbus
