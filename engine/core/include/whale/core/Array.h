#pragma once

#include <initializer_list>
#include <memory>
#include <type_traits>
#include <utility>

#include "whale/core/Config.h"
#include "whale/math/Math.h"
#include <algorithm>
#include <array>
#include <cstddef>
#include <functional>
#include <iterator>
#include <limits>
#include <list>
#include <map>
#include <optional>
#include <ranges>
#include <span>
#include <string_view>
#include <string>
#include <unordered_map>
#include <vector>

namespace whale {

// Contiguous, growable array. The only dynamic container used by core code.
//
// Invariants:
//  - [0, size_) contains constructed objects.
//  - [size_, capacity_) contains raw, uninitialized storage.
//  - capacity_ is either 0 or a power-of-two multiple of the growth policy.
template <typename T>
class Array {
public:
    using value_type = T;
    using iterator = T*;
    using const_iterator = const T*;

    Array() = default;

    explicit Array(usize initial_capacity) { reserve(initial_capacity); }

    Array(std::initializer_list<T> values) {
        reserve(values.size());
        for (const T& value : values) {
            push_back(value);
        }
    }

    ~Array() {
        clear();
        free_storage(data_, capacity_);
    }

    Array(const Array& other) {
        reserve(other.size_);
        for (const T& value : other) {
            push_back(value);
        }
    }

    Array& operator=(const Array& other) {
        if (this == &other) {
            return *this;
        }
        clear();
        reserve(other.size_);
        for (const T& value : other) {
            push_back(value);
        }
        return *this;
    }

    Array(Array&& other) noexcept
        : data_(other.data_), size_(other.size_), capacity_(other.capacity_) {
        other.data_ = nullptr;
        other.size_ = 0;
        other.capacity_ = 0;
    }

    Array& operator=(Array&& other) noexcept {
        if (this == &other) {
            return *this;
        }
        clear();
        free_storage(data_, capacity_);
        data_ = other.data_;
        size_ = other.size_;
        capacity_ = other.capacity_;
        other.data_ = nullptr;
        other.size_ = 0;
        other.capacity_ = 0;
        return *this;
    }

    void reserve(usize new_capacity) {
        if (new_capacity <= capacity_) {
            return;
        }
        reallocate(new_capacity);
    }

    void resize(usize new_size) {
        if (new_size < size_) {
            std::destroy_n(data_ + new_size, size_ - new_size);
            size_ = new_size;
            return;
        }
        if (new_size > size_) {
            reserve(new_size);
            usize constructed = size_;
            try {
                for (usize index = size_; index < new_size; ++index) {
                    std::construct_at(data_ + index);
                    ++constructed;
                }
            } catch (...) {
                std::destroy_n(data_ + size_, constructed - size_);
                throw;
            }
            size_ = new_size;
        }
    }

    template <typename... Args>
    T& emplace_back(Args&&... args) {
        if (size_ == capacity_) {
            reallocate(capacity_ == 0 ? 8 : capacity_ * 2);
        }
        std::construct_at(data_ + size_, std::forward<Args>(args)...);
        ++size_;
        return data_[size_ - 1];
    }

    void push_back(const T& value) { emplace_back(value); }
    void push_back(T&& value) { emplace_back(std::move(value)); }

    void pop_back() {
        WHALE_ASSERT(size_ > 0, "pop_back on an empty Array");
        --size_;
        std::destroy_at(data_ + size_);
    }

    void clear() noexcept {
        if (data_ != nullptr) {
            std::destroy_n(data_, size_);
        }
        size_ = 0;
    }

    [[nodiscard]] T& operator[](usize index) {
        WHALE_ASSERT(index < size_, "Array index out of bounds");
        return data_[index];
    }

    [[nodiscard]] const T& operator[](usize index) const {
        WHALE_ASSERT(index < size_, "Array index out of bounds");
        return data_[index];
    }

    [[nodiscard]] T& front() {
        WHALE_ASSERT(size_ > 0, "front on an empty Array");
        return data_[0];
    }
    [[nodiscard]] const T& front() const {
        WHALE_ASSERT(size_ > 0, "front on an empty Array");
        return data_[0];
    }
    [[nodiscard]] T& back() {
        WHALE_ASSERT(size_ > 0, "back on an empty Array");
        return data_[size_ - 1];
    }
    [[nodiscard]] const T& back() const {
        WHALE_ASSERT(size_ > 0, "back on an empty Array");
        return data_[size_ - 1];
    }

    [[nodiscard]] T* data() noexcept { return data_; }
    [[nodiscard]] const T* data() const noexcept { return data_; }
    [[nodiscard]] usize size() const noexcept { return size_; }
    [[nodiscard]] usize capacity() const noexcept { return capacity_; }
    [[nodiscard]] bool empty() const noexcept { return size_ == 0; }

    [[nodiscard]] iterator begin() noexcept { return data_; }
    [[nodiscard]] iterator end() noexcept { return data_ + size_; }
    [[nodiscard]] const_iterator begin() const noexcept { return data_; }
    [[nodiscard]] const_iterator end() const noexcept { return data_ + size_; }

private:
    [[nodiscard]] static T* allocate_storage(usize count) {
        // A noinline boundary: the optimiser inlines this tiny helper and then
        // cannot relate the region size returned by ::operator new to the
        // constructs that follow, which trips -Wstringop-overflow on some GCC
        // builds even though every access is in bounds.
        return allocate_storage_impl(count);
    }

    [[nodiscard]] __attribute__((noinline)) static T* allocate_storage_impl(usize count) {
        const usize bytes = count * sizeof(T);
        if constexpr (alignof(T) > __STDCPP_DEFAULT_NEW_ALIGNMENT__) {
            return static_cast<T*>(::operator new(bytes, std::align_val_t{alignof(T)}));
        } else {
            return static_cast<T*>(::operator new(bytes));
        }
    }

    static void free_storage(T* pointer, usize count) noexcept {
        (void)count;
        if (pointer == nullptr) {
            return;
        }
        if constexpr (alignof(T) > __STDCPP_DEFAULT_NEW_ALIGNMENT__) {
            ::operator delete(pointer, std::align_val_t{alignof(T)});
        } else {
            ::operator delete(pointer);
        }
    }

    void reallocate(usize new_capacity) {
        T* new_data = allocate_storage(new_capacity);

        usize constructed = 0;
        try {
            if constexpr (std::is_nothrow_move_constructible_v<T>) {
                for (usize index = 0; index < size_; ++index) {
                    ::new (static_cast<void*>(new_data + index)) T(std::move(data_[index]));
                    ++constructed;
                }
            } else {
                for (usize index = 0; index < size_; ++index) {
                    ::new (static_cast<void*>(new_data + index)) T(data_[index]);
                    ++constructed;
                }
            }
        } catch (...) {
            std::destroy_n(new_data, constructed);
            free_storage(new_data, new_capacity);
            throw;
        }

        std::destroy_n(data_, size_);
        free_storage(data_, capacity_);
        data_ = new_data;
        capacity_ = new_capacity;
    }

    T* data_ = nullptr;
    usize size_ = 0;
    usize capacity_ = 0;
};


// ==== rbmap (merged into Array.h) ====

// Rbmap: an ordered map<K, V> backed by a red-black tree with parent
// pointers. Insert/erase/find/lower_bound are logarithmic;
// iteration is in key order. validate() checks every red-black
// invariant (BST order, red nodes have black children, equal black
// height, consistent parent links) and is there for tests and
// debugging builds.



namespace rbmap {

template <typename K, typename V, typename Compare = std::less<K>>
class RbMap {
    enum class Color { Red, Black };

    struct Node {
        std::pair<K, V> entry;
        Color color = Color::Red;
        Node* parent = nullptr;
        Node* left = nullptr;
        Node* right = nullptr;
    };

public:
    using key_type = K;
    using mapped_type = V;
    using value_type = std::pair<K, V>;
    using size_type = std::size_t;

    class iterator {
    public:
        iterator() = default;
        iterator(Node* node, Node* root) : node_(node), root_(root) {}

        value_type& operator*() const { return node_->entry; }
        value_type* operator->() const { return &node_->entry; }

        iterator& operator++() {
            node_ = next_node(node_);
            return *this;
        }
        iterator operator++(int) {
            iterator copy = *this;
            ++(*this);
            return copy;
        }
        iterator& operator--() {
            node_ = prev_node(node_, root_);
            return *this;
        }
        iterator operator--(int) {
            iterator copy = *this;
            --(*this);
            return copy;
        }

        friend bool operator==(const iterator& a, const iterator& b) { return a.node_ == b.node_; }
        friend bool operator!=(const iterator& a, const iterator& b) { return a.node_ != b.node_; }

    private:
        static Node* next_node(Node* node) {
            if (node == nullptr) {
                return nullptr;
            }
            if (node->right != nullptr) {
                Node* current = node->right;
                while (current->left != nullptr) {
                    current = current->left;
                }
                return current;
            }
            Node* parent = node->parent;
            while (parent != nullptr && node == parent->right) {
                node = parent;
                parent = parent->parent;
            }
            return parent;
        }
        static Node* prev_node(Node* node, Node* root) {
            if (node == nullptr) {
                // Decrementing end() lands on the maximum.
                Node* current = root;
                if (current == nullptr) {
                    return nullptr;
                }
                while (current->right != nullptr) {
                    current = current->right;
                }
                return current;
            }
            if (node->left != nullptr) {
                Node* current = node->left;
                while (current->right != nullptr) {
                    current = current->right;
                }
                return current;
            }
            Node* parent = node->parent;
            while (parent != nullptr && node == parent->left) {
                node = parent;
                parent = parent->parent;
            }
            return parent;
        }

        Node* node_ = nullptr;
        Node* root_ = nullptr;
    };

    RbMap() = default;
    RbMap(const RbMap&) = delete;
    RbMap& operator=(const RbMap&) = delete;
    RbMap(RbMap&& other) noexcept
        : root_(other.root_), size_(other.size_), compare_(other.compare_) {
        other.root_ = nullptr;
        other.size_ = 0;
    }
    RbMap& operator=(RbMap&& other) noexcept {
        if (this != &other) {
            clear();
            root_ = other.root_;
            size_ = other.size_;
            compare_ = other.compare_;
            other.root_ = nullptr;
            other.size_ = 0;
        }
        return *this;
    }
    ~RbMap() { clear(); }

    // Returns true when a new key was inserted (false: overwritten).
    bool insert(const K& key, const V& value) {
        Node* parent = nullptr;
        Node* current = root_;
        while (current != nullptr) {
            parent = current;
            if (compare_(key, current->entry.first)) {
                current = current->left;
            } else if (compare_(current->entry.first, key)) {
                current = current->right;
            } else {
                current->entry.second = value;
                return false;
            }
        }
        Node* node = new Node{value_type{key, value}, Color::Red, parent, nullptr, nullptr};
        if (parent == nullptr) {
            root_ = node;
        } else if (compare_(key, parent->entry.first)) {
            parent->left = node;
        } else {
            parent->right = node;
        }
        ++size_;
        insert_fixup(node);
        return true;
    }

    bool erase(const K& key) {
        Node* node = find_node(key);
        if (node == nullptr) {
            return false;
        }
        erase_node(node);
        return true;
    }

    [[nodiscard]] iterator find(const K& key) { return iterator{find_node(key), root_}; }
    [[nodiscard]] iterator find(const K& key) const {
        return iterator{find_node(key), root_};
    }
    [[nodiscard]] bool contains(const K& key) const { return find_node(key) != nullptr; }
    [[nodiscard]] bool empty() const { return size_ == 0; }
    [[nodiscard]] size_type size() const { return size_; }

    [[nodiscard]] iterator lower_bound(const K& key) {
        return iterator{lower_bound_node(key), root_};
    }
    [[nodiscard]] iterator lower_bound(const K& key) const {
        return iterator{lower_bound_node(key), root_};
    }
    [[nodiscard]] iterator upper_bound(const K& key) {
        return iterator{upper_bound_node(key), root_};
    }
    [[nodiscard]] iterator upper_bound(const K& key) const {
        return iterator{upper_bound_node(key), root_};
    }

    [[nodiscard]] iterator begin() { return iterator{minimum(root_), root_}; }
    [[nodiscard]] iterator begin() const { return iterator{minimum(root_), root_}; }
    [[nodiscard]] iterator end() const { return iterator{nullptr, root_}; }

    void clear() {
        destroy(root_);
        root_ = nullptr;
        size_ = 0;
    }

    // Full invariant audit (used by tests/debugging).
    [[nodiscard]] bool validate() const {
        if (root_ == nullptr) {
            return size_ == 0;
        }
        if (root_->parent != nullptr || root_->color != Color::Black) {
            return false;
        }
        usize counted = 0;
        const int black_height = validate_node(root_, nullptr, nullptr, counted);
        return black_height >= 0 && counted == size_;
    }

private:
    static Node* minimum(Node* node) {
        if (node == nullptr) {
            return nullptr;
        }
        while (node->left != nullptr) {
            node = node->left;
        }
        return node;
    }
    static Node* maximum(Node* node) {
        if (node == nullptr) {
            return nullptr;
        }
        while (node->right != nullptr) {
            node = node->right;
        }
        return node;
    }

    [[nodiscard]] Node* find_node(const K& key) const {
        Node* current = root_;
        while (current != nullptr) {
            if (compare_(key, current->entry.first)) {
                current = current->left;
            } else if (compare_(current->entry.first, key)) {
                current = current->right;
            } else {
                return current;
            }
        }
        return nullptr;
    }

    [[nodiscard]] Node* lower_bound_node(const K& key) const {
        Node* current = root_;
        Node* candidate = nullptr;
        while (current != nullptr) {
            if (!compare_(current->entry.first, key)) {
                candidate = current;
                current = current->left;
            } else {
                current = current->right;
            }
        }
        return candidate;
    }

    [[nodiscard]] Node* upper_bound_node(const K& key) const {
        Node* current = root_;
        Node* candidate = nullptr;
        while (current != nullptr) {
            if (compare_(key, current->entry.first)) {
                candidate = current;
                current = current->left;
            } else {
                current = current->right;
            }
        }
        return candidate;
    }

    void destroy(Node* node) {
        if (node == nullptr) {
            return;
        }
        destroy(node->left);
        destroy(node->right);
        delete node;
    }

    void left_rotate(Node* x) {
        Node* y = x->right;
        x->right = y->left;
        if (y->left != nullptr) {
            y->left->parent = x;
        }
        y->parent = x->parent;
        if (x->parent == nullptr) {
            root_ = y;
        } else if (x == x->parent->left) {
            x->parent->left = y;
        } else {
            x->parent->right = y;
        }
        y->left = x;
        x->parent = y;
    }

    void right_rotate(Node* x) {
        Node* y = x->left;
        x->left = y->right;
        if (y->right != nullptr) {
            y->right->parent = x;
        }
        y->parent = x->parent;
        if (x->parent == nullptr) {
            root_ = y;
        } else if (x == x->parent->right) {
            x->parent->right = y;
        } else {
            x->parent->left = y;
        }
        y->right = x;
        x->parent = y;
    }

    void insert_fixup(Node* node) {
        while (node->parent != nullptr && node->parent->color == Color::Red) {
            Node* grandparent = node->parent->parent;
            if (node->parent == grandparent->left) {
                Node* uncle = grandparent->right;
                if (uncle != nullptr && uncle->color == Color::Red) {
                    node->parent->color = Color::Black;
                    uncle->color = Color::Black;
                    grandparent->color = Color::Red;
                    node = grandparent;
                } else {
                    if (node == node->parent->right) {
                        node = node->parent;
                        left_rotate(node);
                    }
                    node->parent->color = Color::Black;
                    grandparent->color = Color::Red;
                    right_rotate(grandparent);
                }
            } else {
                Node* uncle = grandparent->left;
                if (uncle != nullptr && uncle->color == Color::Red) {
                    node->parent->color = Color::Black;
                    uncle->color = Color::Black;
                    grandparent->color = Color::Red;
                    node = grandparent;
                } else {
                    if (node == node->parent->left) {
                        node = node->parent;
                        right_rotate(node);
                    }
                    node->parent->color = Color::Black;
                    grandparent->color = Color::Red;
                    left_rotate(grandparent);
                }
            }
        }
        root_->color = Color::Black;
    }

    void transplant(Node* old_node, Node* new_node) {
        if (old_node->parent == nullptr) {
            root_ = new_node;
        } else if (old_node == old_node->parent->left) {
            old_node->parent->left = new_node;
        } else {
            old_node->parent->right = new_node;
        }
        if (new_node != nullptr) {
            new_node->parent = old_node->parent;
        }
    }

    void erase_node(Node* z) {
        Node* y = z;
        Color y_color = y->color;
        Node* x = nullptr;
        Node* x_parent = nullptr;
        if (z->left == nullptr) {
            x = z->right;
            x_parent = z->parent;
            transplant(z, z->right);
        } else if (z->right == nullptr) {
            x = z->left;
            x_parent = z->parent;
            transplant(z, z->left);
        } else {
            y = minimum(z->right);
            y_color = y->color;
            x = y->right;
            if (y->parent == z) {
                x_parent = y;
            } else {
                x_parent = y->parent;
                transplant(y, y->right);
                y->right = z->right;
                y->right->parent = y;
            }
            transplant(z, y);
            y->left = z->left;
            y->left->parent = y;
            y->color = z->color;
        }
        delete z;
        --size_;
        if (y_color == Color::Black) {
            delete_fixup(x, x_parent);
        }
    }

    void delete_fixup(Node* x, Node* parent) {
        while (x != root_ && (x == nullptr || x->color == Color::Black)) {
            if (parent == nullptr) {
                break;
            }
            if (x == parent->left) {
                Node* sibling = parent->right;
                if (sibling != nullptr && sibling->color == Color::Red) {
                    sibling->color = Color::Black;
                    parent->color = Color::Red;
                    left_rotate(parent);
                    sibling = parent->right;
                }
                if (sibling == nullptr) {
                    x = parent;
                    parent = parent->parent;
                    continue;
                }
                Node* near_nephew = sibling->left;
                Node* far_nephew = sibling->right;
                const auto is_black = [](const Node* n) { return n == nullptr || n->color == Color::Black; };
                if (is_black(near_nephew) && is_black(far_nephew)) {
                    sibling->color = Color::Red;
                    x = parent;
                    parent = parent->parent;
                } else {
                    if (is_black(far_nephew)) {
                        if (near_nephew != nullptr) {
                            near_nephew->color = Color::Black;
                        }
                        sibling->color = Color::Red;
                        right_rotate(sibling);
                        sibling = parent->right;
                        far_nephew = sibling->right;
                    }
                    sibling->color = parent->color;
                    parent->color = Color::Black;
                    if (far_nephew != nullptr) {
                        far_nephew->color = Color::Black;
                    }
                    left_rotate(parent);
                    x = root_;
                    parent = nullptr;
                }
            } else {
                Node* sibling = parent->left;
                if (sibling != nullptr && sibling->color == Color::Red) {
                    sibling->color = Color::Black;
                    parent->color = Color::Red;
                    right_rotate(parent);
                    sibling = parent->left;
                }
                if (sibling == nullptr) {
                    x = parent;
                    parent = parent->parent;
                    continue;
                }
                Node* near_nephew = sibling->right;
                Node* far_nephew = sibling->left;
                const auto is_black = [](const Node* n) { return n == nullptr || n->color == Color::Black; };
                if (is_black(near_nephew) && is_black(far_nephew)) {
                    sibling->color = Color::Red;
                    x = parent;
                    parent = parent->parent;
                } else {
                    if (is_black(far_nephew)) {
                        if (near_nephew != nullptr) {
                            near_nephew->color = Color::Black;
                        }
                        sibling->color = Color::Red;
                        left_rotate(sibling);
                        sibling = parent->left;
                        far_nephew = sibling->left;
                    }
                    sibling->color = parent->color;
                    parent->color = Color::Black;
                    if (far_nephew != nullptr) {
                        far_nephew->color = Color::Black;
                    }
                    right_rotate(parent);
                    x = root_;
                    parent = nullptr;
                }
            }
        }
        if (x != nullptr) {
            x->color = Color::Black;
        }
    }

    // Returns black height of the subtree, or -1 on any violation.
    int validate_node(const Node* node, const K* lo, const K* hi, usize& counted) const {
        if (node == nullptr) {
            return 1; // null leaves count as black
        }
        ++counted;
        if (lo != nullptr && !compare_(*lo, node->entry.first)) {
            return -1;
        }
        if (hi != nullptr && !compare_(node->entry.first, *hi)) {
            return -1;
        }
        if (node->left != nullptr && node->left->parent != node) {
            return -1;
        }
        if (node->right != nullptr && node->right->parent != node) {
            return -1;
        }
        if (node->color == Color::Red) {
            const auto red_child = [](const Node* c) { return c != nullptr && c->color == Color::Red; };
            if (red_child(node->left) || red_child(node->right)) {
                return -1;
            }
        }
        const int left_height = validate_node(node->left, lo, &node->entry.first, counted);
        if (left_height < 0) {
            return -1;
        }
        const int right_height = validate_node(node->right, &node->entry.first, hi, counted);
        if (right_height < 0 || right_height != left_height) {
            return -1;
        }
        return left_height + (node->color == Color::Black ? 1 : 0);
    }

    Node* root_ = nullptr;
    size_type size_ = 0;
    Compare compare_{};
};

} // namespace whale::rbmap


// ==== sortset (merged into Array.h) ====

// Sortset: a set implemented as a sorted array, in the spirit of
// the engine's TSortedSet. Elements are unique up to equivalence
// under the Compare predicate (neither a<b nor b<a), the array is
// always sorted by that predicate, lookup is binary search, and
// insertion/removal shift the tail (O(n) mutators, O(log n) find).
// It suits low element counts where a node/hash set's overhead
// dominates.
//
// Semantics carried over from the engine version:
//  - add() on an equivalent element REPLACES the stored value
//    (the new payload wins) and reports already_present.
//  - append() likewise lets the incoming value win on duplicates;
//    the move form leaves the source empty (capacity kept).
//  - find_arbitrary() returns the last (largest) element, the
//    engine's fast choice, or nullptr when empty.
//
// Own additions: linear merge union/intersect/difference, an
// index_of()/lower_bound_index() pair, at() returning nullptr out
// of range instead of an asserting handle dereference, values()
// exposing the sorted storage read-only, and validate() checking
// the sorted-unique invariant.



namespace sortset {

template <typename T, typename Compare = std::less<T>>
class SortedSet {
public:
    using value_type = T;
    using compare_type = Compare;

    struct AddOutcome {
        usize index = 0; // position of the (new or replaced) element
        bool already_present = false;
    };

    SortedSet() = default;

    SortedSet(std::initializer_list<T> values) {
        elements_.reserve(values.size());
        for (const T& value : values) {
            add(value);
        }
    }

    [[nodiscard]] bool empty() const noexcept { return elements_.empty(); }
    [[nodiscard]] usize size() const noexcept { return elements_.size(); }
    [[nodiscard]] usize capacity() const noexcept { return elements_.capacity(); }

    void reserve(usize count) { elements_.reserve(count); }
    // Empties the set, keeping allocated capacity.
    void clear() noexcept { elements_.clear(); }
    void shrink_to_fit() { elements_.shrink_to_fit(); }

    // Inserts value in sorted position; on an equivalent element
    // the stored value is replaced by the new one.
    AddOutcome add(const T& value) {
        const usize pos = lower_bound_index(value);
        const bool exists = pos < elements_.size() && equivalent(elements_[pos], value);
        if (exists) {
            elements_[pos] = value;
        } else {
            elements_.insert(elements_.begin() + static_cast<std::ptrdiff_t>(pos), value);
        }
        return AddOutcome{pos, exists};
    }

    AddOutcome add(T&& value) {
        const usize pos = lower_bound_index(value);
        const bool exists = pos < elements_.size() && equivalent(elements_[pos], value);
        if (exists) {
            elements_[pos] = std::move(value);
        } else {
            elements_.insert(elements_.begin() + static_cast<std::ptrdiff_t>(pos),
                             std::move(value));
        }
        return AddOutcome{pos, exists};
    }

    // Returns the stored element equivalent to value, inserting
    // value only when absent (an existing payload is kept, unlike
    // add()). The returned pointer is valid until the next
    // mutation of the set.
    T* find_or_add(const T& value, bool* already_present = nullptr) {
        const usize pos = lower_bound_index(value);
        const bool exists = pos < elements_.size() && equivalent(elements_[pos], value);
        if (already_present != nullptr) {
            *already_present = exists;
        }
        if (exists) {
            return &elements_[pos];
        }
        elements_.insert(elements_.begin() + static_cast<std::ptrdiff_t>(pos), value);
        return &elements_[pos];
    }

    [[nodiscard]] T* find(const T& value) noexcept {
        const std::optional<usize> pos = index_of(value);
        return pos.has_value() ? &elements_[*pos] : nullptr;
    }
    [[nodiscard]] const T* find(const T& value) const noexcept {
        const std::optional<usize> pos = index_of(value);
        return pos.has_value() ? &elements_[*pos] : nullptr;
    }

    [[nodiscard]] bool contains(const T& value) const noexcept {
        return index_of(value).has_value();
    }

    // Insertion point of value: first element not less than value.
    [[nodiscard]] usize lower_bound_index(const T& value) const {
        return static_cast<usize>(
            std::lower_bound(elements_.begin(), elements_.end(), value, comp_) -
            elements_.begin());
    }

    [[nodiscard]] std::optional<usize> index_of(const T& value) const {
        const usize pos = lower_bound_index(value);
        if (pos < elements_.size() && equivalent(elements_[pos], value)) {
            return pos;
        }
        return std::nullopt;
    }

    // Removes the element equivalent to value. True when removed.
    bool remove(const T& value) {
        const std::optional<usize> pos = index_of(value);
        if (!pos.has_value()) {
            return false;
        }
        elements_.erase(elements_.begin() + static_cast<std::ptrdiff_t>(*pos));
        return true;
    }

    // Fast arbitrary element: the largest, or nullptr when empty.
    [[nodiscard]] T* find_arbitrary() noexcept {
        return elements_.empty() ? nullptr : &elements_.back();
    }
    [[nodiscard]] const T* find_arbitrary() const noexcept {
        return elements_.empty() ? nullptr : &elements_.back();
    }

    // Checked positional access (precondition-free).
    [[nodiscard]] T* at(usize index) noexcept {
        return index < elements_.size() ? &elements_[index] : nullptr;
    }
    [[nodiscard]] const T* at(usize index) const noexcept {
        return index < elements_.size() ? &elements_[index] : nullptr;
    }
    // Unchecked positional access: index must be in range.
    T& operator[](usize index) { return elements_[index]; }
    const T& operator[](usize index) const { return elements_[index]; }

    // Adds every element of other; on duplicates other's value wins.
    void append(const SortedSet& other) {
        if (this == &other) {
            const SortedSet copy = other;
            append(copy);
            return;
        }
        for (const T& value : other.elements_) {
            add(value);
        }
    }

    // Move-append: elements are moved in (incoming wins on
    // duplicates) and the source is left empty, capacity kept.
    void append(SortedSet&& other) {
        if (this == &other) {
            return;
        }
        for (T& value : other.elements_) {
            add(std::move(value));
        }
        other.clear();
    }

    void append(std::span<const T> values) {
        for (const T& value : values) {
            add(value);
        }
    }

    void append(std::initializer_list<T> values) {
        for (const T& value : values) {
            add(value);
        }
    }

    // Linear merge set operations. On equivalence in union_with
    // this set's element wins; intersect/difference keep this
    // set's elements. All three leave both operands untouched.
    [[nodiscard]] SortedSet union_with(const SortedSet& other) const {
        SortedSet result;
        result.elements_.reserve(size() + other.size());
        usize i = 0;
        usize j = 0;
        while (i < size() && j < other.size()) {
            if (equivalent(elements_[i], other.elements_[j])) {
                result.elements_.push_back(elements_[i]);
                ++i;
                ++j;
            } else if (comp_(other.elements_[j], elements_[i])) {
                result.elements_.push_back(other.elements_[j]);
                ++j;
            } else {
                result.elements_.push_back(elements_[i]);
                ++i;
            }
        }
        for (; i < size(); ++i) {
            result.elements_.push_back(elements_[i]);
        }
        for (; j < other.size(); ++j) {
            result.elements_.push_back(other.elements_[j]);
        }
        return result;
    }

    [[nodiscard]] SortedSet intersect_with(const SortedSet& other) const {
        SortedSet result;
        usize i = 0;
        usize j = 0;
        while (i < size() && j < other.size()) {
            if (equivalent(elements_[i], other.elements_[j])) {
                result.elements_.push_back(elements_[i]);
                ++i;
                ++j;
            } else if (comp_(other.elements_[j], elements_[i])) {
                ++j;
            } else {
                ++i;
            }
        }
        return result;
    }

    [[nodiscard]] SortedSet difference_with(const SortedSet& other) const {
        SortedSet result;
        usize i = 0;
        usize j = 0;
        while (i < size() && j < other.size()) {
            if (equivalent(elements_[i], other.elements_[j])) {
                ++i;
                ++j;
            } else if (comp_(other.elements_[j], elements_[i])) {
                ++j;
            } else {
                result.elements_.push_back(elements_[i]);
                ++i;
            }
        }
        for (; i < size(); ++i) {
            result.elements_.push_back(elements_[i]);
        }
        return result;
    }

    [[nodiscard]] const std::vector<T>& values() const noexcept { return elements_; }
    [[nodiscard]] std::vector<T> array() const { return elements_; }

    // Sorted-unique invariant check (debug/test aid).
    [[nodiscard]] bool validate() const {
        for (usize i = 1; i < elements_.size(); ++i) {
            if (!comp_(elements_[i - 1], elements_[i])) {
                return false;
            }
        }
        return true;
    }

    // Elementwise equality of the sorted storage (the predicate
    // instances themselves are not compared).
    bool operator==(const SortedSet& other) const { return elements_ == other.elements_; }
    bool operator!=(const SortedSet& other) const { return !(*this == other); }

    auto begin() noexcept { return elements_.begin(); }
    auto begin() const noexcept { return elements_.begin(); }
    auto end() noexcept { return elements_.end(); }
    auto end() const noexcept { return elements_.end(); }
    [[nodiscard]] auto rbegin() noexcept { return elements_.rbegin(); }
    [[nodiscard]] auto rbegin() const noexcept { return elements_.rbegin(); }
    [[nodiscard]] auto rend() noexcept { return elements_.rend(); }
    [[nodiscard]] auto rend() const noexcept { return elements_.rend(); }

private:
    [[nodiscard]] bool equivalent(const T& a, const T& b) const {
        return !comp_(a, b) && !comp_(b, a);
    }

    std::vector<T> elements_;
    Compare comp_{};
};

} // namespace whale::sortset


// ==== sortmap (merged into Array.h) ====

// Sortmap: a key -> value map implemented as a sorted array of
// pairs, in the spirit of the engine's TSortedMap. Keys are
// unique up to equivalence under the Compare predicate, pairs
// stay sorted by key, lookup is binary search, and insertion or
// removal shifts the tail. Suited to low entry counts where a
// node/hash map's overhead dominates.
//
// Semantics carried over from the engine version:
//  - add(key, value) SETS the value: an existing equivalent key
//    has its value replaced.
//  - add(key) alone resets the value to a default-constructed one
//    (here: set_default()).
//  - append() lets the incoming map win on duplicate keys; the
//    move form leaves the source empty (capacity kept).
//  - find_arbitrary() returns the last (largest-key) pair.
//
// Own deviations, documented:
//  - Accessors return pointers (valid until the next mutation)
//    instead of references, and at() returns nullptr for a
//    missing key instead of asserting like FindChecked;
//    find_and_remove() returns std::optional instead of throwing.
//  - operator[](key) keeps the engine's precondition (key
//    present); positional access goes through at_position()
//    because an integral key would clash with an index overload.
//  - remove_and_copy() leaves the output untouched on a miss.
//
// Key must be default-constructible only where set_default /
// find_ref defaults are used; Value likewise for those paths.



namespace sortmap {

template <typename K, typename V, typename Compare = std::less<K>>
class SortedMap {
public:
    using key_type = K;
    using mapped_type = V;
    using entry_type = std::pair<K, V>;
    using compare_type = Compare;

    SortedMap() = default;

    SortedMap(std::initializer_list<entry_type> entries) {
        entries_.reserve(entries.size());
        for (const entry_type& entry : entries) {
            add(entry.first, entry.second);
        }
    }

    [[nodiscard]] bool empty() const noexcept { return entries_.empty(); }
    [[nodiscard]] usize size() const noexcept { return entries_.size(); }
    [[nodiscard]] usize capacity() const noexcept { return entries_.capacity(); }

    void reserve(usize count) { entries_.reserve(count); }
    // Empties the map, keeping allocated capacity.
    void clear() noexcept { entries_.clear(); }
    void shrink_to_fit() { entries_.shrink_to_fit(); }

    // Sets the value for key (replacing any existing one) and
    // returns a pointer to the stored value.
    V* add(const K& key, const V& value) {
        return emplace_at(key, [&] { return value; });
    }
    V* add(const K& key, V&& value) {
        return emplace_at(key, [&] { return std::move(value); });
    }
    V* add(K&& key, const V& value) {
        return emplace_at(std::move(key), [&] { return value; });
    }
    V* add(K&& key, V&& value) {
        return emplace_at(std::move(key), [&] { return std::move(value); });
    }

    // Sets key's value to a default-constructed V (inserting the
    // key when absent, resetting it when present).
    V* set_default(const K& key) { return emplace_at(key, [] { return V{}; }); }
    V* set_default(K&& key) { return emplace_at(std::move(key), [] { return V{}; }); }

    // Returns the value for key, default-inserting when absent;
    // an existing value is kept (unlike add()).
    V* find_or_add(const K& key) {
        if (V* found = find(key)) {
            return found;
        }
        return set_default(key);
    }
    V* find_or_add(K&& key) {
        if (V* found = find(key)) {
            return found;
        }
        return set_default(std::move(key));
    }

    [[nodiscard]] V* find(const K& key) noexcept {
        const std::optional<usize> pos = index_of(key);
        return pos.has_value() ? &entries_[*pos].second : nullptr;
    }
    [[nodiscard]] const V* find(const K& key) const noexcept {
        const std::optional<usize> pos = index_of(key);
        return pos.has_value() ? &entries_[*pos].second : nullptr;
    }

    // Fail-safe checked access: nullptr when the key is absent.
    [[nodiscard]] V* at(const K& key) noexcept { return find(key); }
    [[nodiscard]] const V* at(const K& key) const noexcept { return find(key); }

    // Precondition: key is present (like the engine's operator[]
    // over FindChecked). Use at() for untrusted keys.
    V& operator[](const K& key) { return *find(key); }
    const V& operator[](const K& key) const { return *find(key); }

    // Copy of the value for key, or a default / given fallback.
    [[nodiscard]] V find_ref(const K& key) const {
        const V* found = find(key);
        return found != nullptr ? *found : V{};
    }
    [[nodiscard]] V find_ref(const K& key, const V& fallback) const {
        const V* found = find(key);
        return found != nullptr ? *found : fallback;
    }

    // Linear scan for the key holding value (needs V equality).
    [[nodiscard]] const K* find_key(const V& value) const noexcept {
        for (const entry_type& entry : entries_) {
            if (entry.second == value) {
                return &entry.first;
            }
        }
        return nullptr;
    }

    [[nodiscard]] bool contains(const K& key) const noexcept {
        return index_of(key).has_value();
    }

    // Insertion point of key: first entry whose key is not less.
    [[nodiscard]] usize lower_bound_index(const K& key) const {
        return static_cast<usize>(
            std::lower_bound(entries_.begin(), entries_.end(), key,
                             [this](const entry_type& entry, const K& value) {
                                 return comp_(entry.first, value);
                             }) -
            entries_.begin());
    }

    [[nodiscard]] std::optional<usize> index_of(const K& key) const {
        const usize pos = lower_bound_index(key);
        if (pos < entries_.size() && equivalent(entries_[pos].first, key)) {
            return pos;
        }
        return std::nullopt;
    }

    // Positional access (sorted order), checked.
    [[nodiscard]] entry_type* at_position(usize index) noexcept {
        return index < entries_.size() ? &entries_[index] : nullptr;
    }
    [[nodiscard]] const entry_type* at_position(usize index) const noexcept {
        return index < entries_.size() ? &entries_[index] : nullptr;
    }

    // Fast arbitrary entry: the largest-key pair (or nullptr).
    [[nodiscard]] entry_type* find_arbitrary() noexcept {
        return entries_.empty() ? nullptr : &entries_.back();
    }
    [[nodiscard]] const entry_type* find_arbitrary() const noexcept {
        return entries_.empty() ? nullptr : &entries_.back();
    }

    bool remove(const K& key) {
        const std::optional<usize> pos = index_of(key);
        if (!pos.has_value()) {
            return false;
        }
        entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(*pos));
        return true;
    }

    // Removes key, moving its value into out. On a miss out is
    // left untouched and false is returned.
    bool remove_and_copy(const K& key, V& out) {
        const std::optional<usize> pos = index_of(key);
        if (!pos.has_value()) {
            return false;
        }
        out = std::move(entries_[*pos].second);
        entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(*pos));
        return true;
    }

    // Removes key and returns its value; nullopt when absent.
    std::optional<V> find_and_remove(const K& key) {
        const std::optional<usize> pos = index_of(key);
        if (!pos.has_value()) {
            return std::nullopt;
        }
        std::optional<V> removed{std::move(entries_[*pos].second)};
        entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(*pos));
        return removed;
    }

    // Adds every entry of other; duplicate keys take other's value.
    void append(const SortedMap& other) {
        if (this == &other) {
            const SortedMap copy = other;
            append(copy);
            return;
        }
        entries_.reserve(size() + other.size());
        for (const entry_type& entry : other.entries_) {
            add(entry.first, entry.second);
        }
    }

    // Move-append: entries move in (incoming wins) and the source
    // is left empty, capacity kept.
    void append(SortedMap&& other) {
        if (this == &other) {
            return;
        }
        entries_.reserve(size() + other.size());
        for (entry_type& entry : other.entries_) {
            add(std::move(entry.first), std::move(entry.second));
        }
        other.clear();
    }

    [[nodiscard]] const std::vector<entry_type>& entries() const noexcept {
        return entries_;
    }
    [[nodiscard]] std::vector<K> keys() const {
        std::vector<K> out;
        out.reserve(entries_.size());
        for (const entry_type& entry : entries_) {
            out.push_back(entry.first);
        }
        return out;
    }
    [[nodiscard]] std::vector<V> values() const {
        std::vector<V> out;
        out.reserve(entries_.size());
        for (const entry_type& entry : entries_) {
            out.push_back(entry.second);
        }
        return out;
    }

    // Sorted-unique-keys invariant check (debug/test aid).
    [[nodiscard]] bool validate() const {
        for (usize i = 1; i < entries_.size(); ++i) {
            if (!comp_(entries_[i - 1].first, entries_[i].first)) {
                return false;
            }
        }
        return true;
    }

    bool operator==(const SortedMap& other) const { return entries_ == other.entries_; }
    bool operator!=(const SortedMap& other) const { return !(*this == other); }

    auto begin() noexcept { return entries_.begin(); }
    auto begin() const noexcept { return entries_.begin(); }
    auto end() noexcept { return entries_.end(); }
    auto end() const noexcept { return entries_.end(); }
    [[nodiscard]] auto rbegin() noexcept { return entries_.rbegin(); }
    [[nodiscard]] auto rbegin() const noexcept { return entries_.rbegin(); }
    [[nodiscard]] auto rend() noexcept { return entries_.rend(); }
    [[nodiscard]] auto rend() const noexcept { return entries_.rend(); }

private:
    [[nodiscard]] bool equivalent(const K& a, const K& b) const {
        return !comp_(a, b) && !comp_(b, a);
    }

    // Finds key's slot (lower_bound), replaces its value when
    // present, otherwise inserts make_value() there.
    template <typename MakeValue>
    V* emplace_at(const K& key, MakeValue&& make_value) {
        const usize pos = lower_bound_index(key);
        if (pos < entries_.size() && equivalent(entries_[pos].first, key)) {
            entries_[pos].second = make_value();
            return &entries_[pos].second;
        }
        entries_.insert(entries_.begin() + static_cast<std::ptrdiff_t>(pos),
                        entry_type{key, make_value()});
        return &entries_[pos].second;
    }

    template <typename MakeValue>
    V* emplace_at(K&& key, MakeValue&& make_value) {
        const usize pos = lower_bound_index(key);
        if (pos < entries_.size() && equivalent(entries_[pos].first, key)) {
            entries_[pos].second = make_value();
            return &entries_[pos].second;
        }
        entries_.insert(entries_.begin() + static_cast<std::ptrdiff_t>(pos),
                        entry_type{std::move(key), make_value()});
        return &entries_[pos].second;
    }

    std::vector<entry_type> entries_;
    Compare comp_{};
};

} // namespace whale::sortmap


// ==== binheap (merged into Array.h) ====

// Binheap: an indexed binary heap in the spirit of the engine's
// FBinaryHeap. Elements live outside the heap under caller-chosen
// indexes; the heap stores one key per index and keeps the
// smallest key on top, so an outside array indexed the same way
// stays in sync through add/update/remove by index alone.
//
// Own deviations from the engine version, documented:
//  - Misuse is reported, not asserted: add() on a present index,
//    update()/remove() on an absent one, and top()/pop() on an
//    empty heap return false/std::nullopt instead of crashing.
//  - key_of() returns a pointer (nullptr when absent) rather
//    than asserting presence.
//  - Storage is std::vector and grows on demand; the index space
//    grows to fit the largest index used or requested. The value
//    numeric_limits<IndexType>::max() is reserved as the internal
//    "absent" sentinel, so that index value must not be used.
//    Key must be default-constructible and less-than comparable
//    (smallest key on top); equal keys pop in unspecified order.



namespace binheap {

template <typename Key, typename Index = u32>
class IndexedHeap {
    static_assert(std::is_unsigned_v<Index>, "binheap index type must be unsigned");

    static constexpr Index kAbsent = std::numeric_limits<Index>::max();

public:
    IndexedHeap() = default;
    IndexedHeap(usize heap_capacity, usize index_capacity) {
        heap_.reserve(heap_capacity);
        ensure_index_capacity(index_capacity);
    }

    IndexedHeap(const IndexedHeap&) = delete;
    IndexedHeap& operator=(const IndexedHeap&) = delete;
    IndexedHeap(IndexedHeap&&) = default;
    IndexedHeap& operator=(IndexedHeap&&) = default;

    [[nodiscard]] bool empty() const noexcept { return heap_.empty(); }
    [[nodiscard]] usize size() const noexcept { return heap_.size(); }
    [[nodiscard]] usize heap_capacity() const noexcept { return heap_.capacity(); }
    [[nodiscard]] usize index_capacity() const noexcept { return keys_.size(); }

    // Empties the heap, keeping allocated capacities.
    void clear() {
        heap_.clear();
        std::fill(positions_.begin(), positions_.end(), kAbsent);
    }

    // Drops all storage (capacities included), back to fresh.
    void release() {
        heap_.clear();
        heap_.shrink_to_fit();
        keys_.clear();
        keys_.shrink_to_fit();
        positions_.clear();
        positions_.shrink_to_fit();
    }

    [[nodiscard]] bool is_present(Index index) const noexcept {
        return index < positions_.size() && positions_[index] != kAbsent;
    }

    // The stored key for a present index, else nullptr.
    [[nodiscard]] const Key* key_of(Index index) const noexcept {
        return is_present(index) ? &keys_[index] : nullptr;
    }

    // Heap-order peek: element at a heap position (0 is the top).
    [[nodiscard]] std::optional<Index> peek_at(usize heap_pos) const noexcept {
        if (heap_pos >= heap_.size()) {
            return std::nullopt;
        }
        return heap_[heap_pos];
    }

    [[nodiscard]] std::optional<Index> top() const noexcept {
        if (heap_.empty()) {
            return std::nullopt;
        }
        return heap_.front();
    }

    // Removes and returns the top element's index.
    std::optional<Index> pop() {
        if (heap_.empty()) {
            return std::nullopt;
        }
        const Index removed = heap_.front();
        const Index last = heap_.back();
        heap_.pop_back();
        positions_[removed] = kAbsent;
        if (!heap_.empty()) {
            heap_.front() = last;
            positions_[last] = 0;
            down_heap(0);
        }
        return removed;
    }

    // Inserts (key, index). False when the index is already present.
    bool add(Key key, Index index) {
        if (is_present(index)) {
            return false;
        }
        ensure_index_capacity(static_cast<usize>(index) + 1);
        keys_[index] = key;
        positions_[index] = static_cast<Index>(heap_.size());
        heap_.push_back(index);
        up_heap(heap_.size() - 1);
        return true;
    }

    // Re-keys a present index, sifting it the needed direction.
    bool update(Key key, Index index) {
        if (!is_present(index)) {
            return false;
        }
        keys_[index] = key;
        const usize pos = positions_[index];
        if (pos > 0 && keys_[index] < keys_[heap_[(pos - 1) / 2]]) {
            up_heap(pos);
        } else {
            down_heap(pos);
        }
        return true;
    }

    // Removes a present index; false when absent.
    bool remove(Index index) {
        if (!is_present(index)) {
            return false;
        }
        const usize pos = positions_[index];
        const Index last = heap_.back();
        heap_[pos] = last;
        positions_[last] = static_cast<Index>(pos);
        heap_.pop_back();
        positions_[index] = kAbsent;
        if (pos < heap_.size()) {
            // The moved element may need to go either way: sift up
            // when it undercuts its new parent, otherwise down.
            if (pos > 0 && keys_[last] < keys_[heap_[(pos - 1) / 2]]) {
                up_heap(pos);
            } else {
                down_heap(pos);
            }
        }
        return true;
    }

private:
    void ensure_index_capacity(usize index_capacity) {
        if (index_capacity <= keys_.size()) {
            return;
        }
        // Grow by repeated doubling from a floor of 32, matching
        // the engine's growth flavour without its fixed buffers.
        usize target = keys_.size() == 0 ? 32 : keys_.size();
        while (target < index_capacity) {
            target *= 2;
        }
        keys_.resize(target);
        positions_.resize(target, kAbsent);
    }

    void up_heap(usize pos) {
        const Index moving = heap_[pos];
        const Key& moving_key = keys_[moving];
        usize i = pos;
        while (i > 0) {
            const usize parent = (i - 1) / 2;
            if (!(moving_key < keys_[heap_[parent]])) {
                break;
            }
            heap_[i] = heap_[parent];
            positions_[heap_[i]] = static_cast<Index>(i);
            i = parent;
        }
        if (i != pos) {
            heap_[i] = moving;
            positions_[moving] = static_cast<Index>(i);
        }
    }

    void down_heap(usize pos) {
        const Index moving = heap_[pos];
        const Key& moving_key = keys_[moving];
        usize i = pos;
        const usize count = heap_.size();
        while (true) {
            const usize left = i * 2 + 1;
            if (left >= count) {
                break;
            }
            const usize right = left + 1;
            usize smallest = left;
            if (right < count && keys_[heap_[right]] < keys_[heap_[left]]) {
                smallest = right;
            }
            if (!(keys_[heap_[smallest]] < moving_key)) {
                break;
            }
            heap_[i] = heap_[smallest];
            positions_[heap_[i]] = static_cast<Index>(i);
            i = smallest;
        }
        if (i != pos) {
            heap_[i] = moving;
            positions_[moving] = static_cast<Index>(i);
        }
    }

    std::vector<Index> heap_;       // heap order: position -> index
    std::vector<Key> keys_;         // per-index key storage
    std::vector<Index> positions_;  // index -> heap position / kAbsent
};

} // namespace whale::binheap


// ==== chunked (merged into Array.h) ====

// Chunked: an array that stores elements in separately allocated
// chunks, in the spirit of the engine's TChunkedArray. A chunk
// holds TargetBytesPerChunk / sizeof(T) elements (at least one),
// so a huge allocation never needs one contiguous block and --
// the point of the design -- an element's address never moves
// when the array grows: chunks are added, never relocated.
//
// Semantics carried over from the engine version:
//  - ChunkedArray(count) sizes to count default elements.
//  - operator[] indexes by division/modulo across chunks.
//  - add_element/emplace append and return the new index;
//    add(count) grows by count default slots and returns the
//    OLD size (the first new index).
//  - copy_to_linear/move_to_linear append into a plain vector
//    (existing destination content preserved); the move form
//    leaves this array empty afterwards.
//  - reserve() only reserves chunk-pointer capacity; chunks are
//    allocated lazily as elements arrive.
//
// Own deviations, documented:
//  - Elements per chunk clamps to at least 1 when sizeof(T)
//    exceeds the byte target (the engine's count becomes 0).
//  - clear() releases every chunk (the engine's Empty(slack)
//    retains slack chunks); reserve() re-grows cheaply.
//  - Slots are default-constructed when their chunk appears and
//    add_element assigns into them, so T must be default-
//    constructible and assignable (the engine placement-news
//    over the slot and asks only for trivial relocatability).
//  - The iterator is index-based random access (the engine's
//    walks chunk pointers and counts steps).



namespace chunked {

template <typename T, usize TargetBytesPerChunk = 16384>
class ChunkedArray {
public:
    using value_type = T;
    static constexpr usize elements_per_chunk =
        TargetBytesPerChunk / sizeof(T) == 0 ? 1 : TargetBytesPerChunk / sizeof(T);

private:
    struct Chunk {
        std::array<T, elements_per_chunk> elements{};
    };

public:

    ChunkedArray() = default;

    explicit ChunkedArray(usize count) { resize_slots(count); }

    ChunkedArray(const ChunkedArray& other) {
        chunks_.reserve(other.chunks_.size());
        for (const T& value : other) {
            add_element(value);
        }
    }

    ChunkedArray& operator=(const ChunkedArray& other) {
        if (this != &other) {
            clear();
            chunks_.reserve(other.chunks_.size());
            for (const T& value : other) {
                add_element(value);
            }
        }
        return *this;
    }

    ChunkedArray(ChunkedArray&& other) noexcept
        : chunks_(std::move(other.chunks_)), size_(other.size_) {
        other.size_ = 0;
    }

    ChunkedArray& operator=(ChunkedArray&& other) noexcept {
        if (this != &other) {
            chunks_ = std::move(other.chunks_);
            size_ = other.size_;
            other.size_ = 0;
        }
        return *this;
    }

    [[nodiscard]] bool empty() const noexcept { return size_ == 0; }
    [[nodiscard]] usize size() const noexcept { return size_; }
    [[nodiscard]] bool is_valid_index(usize index) const noexcept { return index < size_; }

    // Allocated chunks and the element capacity they provide.
    [[nodiscard]] usize chunk_count() const noexcept { return chunks_.size(); }
    [[nodiscard]] usize capacity_elements() const noexcept {
        return chunks_.size() * elements_per_chunk;
    }
    [[nodiscard]] usize allocated_bytes() const noexcept {
        return chunks_.size() * sizeof(Chunk) +
               chunks_.capacity() * sizeof(std::unique_ptr<Chunk>);
    }

    // Precondition: index in range.
    T& operator[](usize index) noexcept { return slot(index); }
    const T& operator[](usize index) const noexcept { return slot(index); }

    // Fail-safe access: nullptr out of range.
    [[nodiscard]] T* at(usize index) noexcept {
        return index < size_ ? &slot(index) : nullptr;
    }
    [[nodiscard]] const T* at(usize index) const noexcept {
        return index < size_ ? &slot(index) : nullptr;
    }

    // Appends one element, returning its index.
    usize add_element(const T& value) {
        const usize index = size_;
        ensure_chunk(index);
        slot(index) = value;
        ++size_;
        return index;
    }

    usize add_element(T&& value) {
        const usize index = size_;
        ensure_chunk(index);
        slot(index) = std::move(value);
        ++size_;
        return index;
    }

    template <typename... Args>
    usize emplace(Args&&... args) {
        T value(std::forward<Args>(args)...);
        return add_element(std::move(value));
    }

    // Grows by count default slots; returns the old size.
    usize add(usize count = 1) {
        const usize old_size = size_;
        resize_slots(old_size + count);
        return old_size;
    }

    void append(std::span<const T> values) {
        for (const T& value : values) {
            add_element(value);
        }
    }

    ChunkedArray& operator+=(std::span<const T> values) {
        append(values);
        return *this;
    }

    ChunkedArray& operator+=(const ChunkedArray& other) {
        if (this == &other) {
            const ChunkedArray copy = other;
            return (*this += copy);
        }
        for (const T& value : other) {
            add_element(value);
        }
        return *this;
    }

    // Appends copies of all elements to destination (its existing
    // content is preserved).
    void copy_to_linear(std::vector<T>& destination) const {
        destination.reserve(destination.size() + size_);
        for (const T& value : *this) {
            destination.push_back(value);
        }
    }

    // Appends moved elements to destination, then empties this.
    void move_to_linear(std::vector<T>& destination) {
        destination.reserve(destination.size() + size_);
        for (T& value : *this) {
            destination.push_back(std::move(value));
        }
        clear();
    }

    // Releases all elements and chunk storage.
    void clear() noexcept {
        chunks_.clear();
        size_ = 0;
    }

    // Reserves chunk-pointer capacity for at least count elements
    // (no chunk is allocated by this call).
    void reserve(usize count) { chunks_.reserve(chunks_for(count)); }

    void shrink_to_fit() { chunks_.shrink_to_fit(); }

    template <bool Const>
    class Iterator {
        using owner_type = std::conditional_t<Const, const ChunkedArray, ChunkedArray>;

    public:
        using iterator_category = std::random_access_iterator_tag;
        using value_type = T;
        using difference_type = std::ptrdiff_t;
        using pointer = std::conditional_t<Const, const T*, T*>;
        using reference = std::conditional_t<Const, const T&, T&>;

        Iterator() noexcept = default;
        Iterator(owner_type* owner, usize index) noexcept : owner_(owner), index_(index) {}

        // Mutable iterator converts to const iterator.
        template <bool OtherConst>
            requires(Const && !OtherConst)
        Iterator(const Iterator<OtherConst>& other) noexcept
            : owner_(other.owner_), index_(other.index_) {}

        [[nodiscard]] reference operator*() const noexcept { return (*owner_)[index_]; }
        [[nodiscard]] pointer operator->() const noexcept { return &(*owner_)[index_]; }
        [[nodiscard]] reference operator[](difference_type offset) const noexcept {
            return (*owner_)[static_cast<usize>(
                static_cast<difference_type>(index_) + offset)];
        }

        Iterator& operator++() noexcept {
            ++index_;
            return *this;
        }
        Iterator operator++(int) noexcept {
            Iterator copy = *this;
            ++index_;
            return copy;
        }
        Iterator& operator--() noexcept {
            --index_;
            return *this;
        }
        Iterator operator--(int) noexcept {
            Iterator copy = *this;
            --index_;
            return copy;
        }
        Iterator& operator+=(difference_type offset) noexcept {
            index_ = static_cast<usize>(static_cast<difference_type>(index_) + offset);
            return *this;
        }
        Iterator& operator-=(difference_type offset) noexcept {
            index_ = static_cast<usize>(static_cast<difference_type>(index_) - offset);
            return *this;
        }
        [[nodiscard]] Iterator operator+(difference_type offset) const noexcept {
            return Iterator{owner_, static_cast<usize>(
                                        static_cast<difference_type>(index_) + offset)};
        }
        [[nodiscard]] Iterator operator-(difference_type offset) const noexcept {
            return Iterator{owner_, static_cast<usize>(
                                        static_cast<difference_type>(index_) - offset)};
        }
        [[nodiscard]] difference_type operator-(const Iterator& other) const noexcept {
            return static_cast<difference_type>(index_) -
                   static_cast<difference_type>(other.index_);
        }
        [[nodiscard]] bool operator==(const Iterator& other) const noexcept {
            return owner_ == other.owner_ && index_ == other.index_;
        }
        [[nodiscard]] bool operator!=(const Iterator& other) const noexcept {
            return !(*this == other);
        }
        [[nodiscard]] auto operator<=>(const Iterator& other) const noexcept {
            return index_ <=> other.index_;
        }

    private:
        template <bool>
        friend class Iterator;
        owner_type* owner_ = nullptr;
        usize index_ = 0;
    };

    using iterator = Iterator<false>;
    using const_iterator = Iterator<true>;

    [[nodiscard]] iterator begin() noexcept { return iterator{this, 0}; }
    [[nodiscard]] const_iterator begin() const noexcept { return const_iterator{this, 0}; }
    [[nodiscard]] iterator end() noexcept { return iterator{this, size_}; }
    [[nodiscard]] const_iterator end() const noexcept { return const_iterator{this, size_}; }

private:
    static constexpr usize chunks_for(usize element_count) noexcept {
        return (element_count + elements_per_chunk - 1) / elements_per_chunk;
    }

    void ensure_chunk(usize index) {
        const usize needed = chunks_for(index + 1);
        while (chunks_.size() < needed) {
            chunks_.push_back(std::make_unique<Chunk>());
        }
    }

    void resize_slots(usize new_size) {
        if (new_size > size_) {
            ensure_chunk(new_size - 1);
        }
        size_ = new_size;
    }

    T& slot(usize index) noexcept {
        return chunks_[index / elements_per_chunk]
            ->elements[index % elements_per_chunk];
    }
    const T& slot(usize index) const noexcept {
        return chunks_[index / elements_per_chunk]
            ->elements[index % elements_per_chunk];
    }

    std::vector<std::unique_ptr<Chunk>> chunks_;
    usize size_ = 0;
};

} // namespace whale::chunked


// ==== deque (merged into Array.h) ====

// Deque: a sequential double-ended queue in the spirit of the
// engine's TDeque. Elements live in one circular buffer framed
// by a head slot and a count; both ends push and pop in O(1)
// amortized time, and indexing wraps around the ring (head +
// index never reaches twice the capacity, so wrapping is one
// conditional subtraction instead of a modulo).
//
// Semantics carried over from the engine version:
//  - emplace_first/emplace_last construct in place and return a
//    reference to the new element; push_* are the copy/move
//    spellings.
//  - try_pop_first/try_pop_last copy the end element out and
//    report false (out untouched) when empty.
//  - clear() destroys all elements but keeps the storage;
//    reserve() grows (linearizing the ring) to fit the request.
//
// Own deviations, documented:
//  - Growth starts at 8 slots and doubles (the engine defers to
//    its allocator's slack policy).
//  - pop_first()/pop_last() return bool (false when empty)
//    instead of asserting non-emptiness; first()/last()/at()
//    return nullptr on empty/out-of-range instead of checking.
//  - release_storage() is the engine's Empty() (clear() here is
//    its Reset()).
//  - Element addresses are stable across pushes/pops that do
//    not grow, and invalidated by growth (relocation), like the
//    engine's contiguous storage.
// T must be default-constructible and assignable (slots are
// default-filled and cleared by assignment).



namespace deque {

template <typename T>
class Deque {
public:
    using value_type = T;

    Deque() = default;

    Deque(std::initializer_list<T> values) {
        reserve(values.size());
        for (const T& value : values) {
            push_last(value);
        }
    }

    Deque(const Deque&) = default;
    Deque& operator=(const Deque&) = default;

    // Move leaves the source truly empty (no elements, no
    // storage), not merely with a moved-from buffer.
    Deque(Deque&& other) noexcept
        : buffer_(std::move(other.buffer_)), head_(other.head_), count_(other.count_) {
        other.head_ = 0;
        other.count_ = 0;
    }

    Deque& operator=(Deque&& other) noexcept {
        if (this != &other) {
            buffer_ = std::move(other.buffer_);
            head_ = other.head_;
            count_ = other.count_;
            other.head_ = 0;
            other.count_ = 0;
        }
        return *this;
    }

    [[nodiscard]] bool empty() const noexcept { return count_ == 0; }
    [[nodiscard]] usize size() const noexcept { return count_; }
    [[nodiscard]] usize capacity() const noexcept { return buffer_.size(); }
    [[nodiscard]] usize allocated_bytes() const noexcept {
        return buffer_.size() * sizeof(T);
    }

    // Precondition: index < size().
    T& operator[](usize index) noexcept { return buffer_[wrap(head_ + index)]; }
    const T& operator[](usize index) const noexcept { return buffer_[wrap(head_ + index)]; }

    [[nodiscard]] T* at(usize index) noexcept {
        return index < count_ ? &buffer_[wrap(head_ + index)] : nullptr;
    }
    [[nodiscard]] const T* at(usize index) const noexcept {
        return index < count_ ? &buffer_[wrap(head_ + index)] : nullptr;
    }

    [[nodiscard]] T* first() noexcept { return empty() ? nullptr : &buffer_[head_]; }
    [[nodiscard]] const T* first() const noexcept {
        return empty() ? nullptr : &buffer_[head_];
    }
    [[nodiscard]] T* last() noexcept {
        return empty() ? nullptr : &buffer_[wrap(head_ + count_ - 1)];
    }
    [[nodiscard]] const T* last() const noexcept {
        return empty() ? nullptr : &buffer_[wrap(head_ + count_ - 1)];
    }

    template <typename... Args>
    T& emplace_last(Args&&... args) {
        grow_if_full();
        const usize tail = wrap(head_ + count_);
        buffer_[tail] = T(std::forward<Args>(args)...);
        ++count_;
        return buffer_[tail];
    }

    template <typename... Args>
    T& emplace_first(Args&&... args) {
        grow_if_full();
        head_ = head_ == 0 ? buffer_.size() - 1 : head_ - 1;
        buffer_[head_] = T(std::forward<Args>(args)...);
        ++count_;
        return buffer_[head_];
    }

    void push_last(const T& value) { emplace_last(value); }
    void push_last(T&& value) { emplace_last(std::move(value)); }
    void push_first(const T& value) { emplace_first(value); }
    void push_first(T&& value) { emplace_first(std::move(value)); }

    // Discarding pops; false when empty.
    bool pop_first() {
        if (empty()) {
            return false;
        }
        buffer_[head_] = T{};
        head_ = wrap(head_ + 1);
        --count_;
        return true;
    }

    bool pop_last() {
        if (empty()) {
            return false;
        }
        buffer_[wrap(head_ + count_ - 1)] = T{};
        --count_;
        return true;
    }

    // Pops with copy-out; false (out untouched) when empty.
    bool try_pop_first(T& out) {
        if (empty()) {
            return false;
        }
        out = std::move(buffer_[head_]);
        buffer_[head_] = T{};
        head_ = wrap(head_ + 1);
        --count_;
        return true;
    }

    bool try_pop_last(T& out) {
        if (empty()) {
            return false;
        }
        T& slot = buffer_[wrap(head_ + count_ - 1)];
        out = std::move(slot);
        slot = T{};
        --count_;
        return true;
    }

    // Destroys all elements, keeps the storage capacity.
    void clear() noexcept {
        std::fill(buffer_.begin(), buffer_.end(), T{});
        head_ = 0;
        count_ = 0;
    }

    // clear() plus releasing the storage entirely.
    void release_storage() {
        clear();
        buffer_.clear();
        buffer_.shrink_to_fit();
    }

    // Grows storage so at least count elements fit, preserving
    // logical order (the ring is linearized on reallocation).
    void reserve(usize count) {
        if (count > capacity()) {
            grow_to(count);
        }
    }

    template <bool Const>
    class Iterator {
        using owner_type = std::conditional_t<Const, const Deque, Deque>;

    public:
        using iterator_category = std::random_access_iterator_tag;
        using value_type = T;
        using difference_type = std::ptrdiff_t;
        using pointer = std::conditional_t<Const, const T*, T*>;
        using reference = std::conditional_t<Const, const T&, T&>;

        Iterator() noexcept = default;
        Iterator(owner_type* owner, usize index) noexcept : owner_(owner), index_(index) {}

        template <bool OtherConst>
            requires(Const && !OtherConst)
        Iterator(const Iterator<OtherConst>& other) noexcept
            : owner_(other.owner_), index_(other.index_) {}

        [[nodiscard]] reference operator*() const noexcept { return (*owner_)[index_]; }
        [[nodiscard]] pointer operator->() const noexcept { return &(*owner_)[index_]; }
        [[nodiscard]] reference operator[](difference_type offset) const noexcept {
            return (*owner_)[static_cast<usize>(
                static_cast<difference_type>(index_) + offset)];
        }

        Iterator& operator++() noexcept {
            ++index_;
            return *this;
        }
        Iterator operator++(int) noexcept {
            Iterator copy = *this;
            ++index_;
            return copy;
        }
        Iterator& operator--() noexcept {
            --index_;
            return *this;
        }
        Iterator operator--(int) noexcept {
            Iterator copy = *this;
            --index_;
            return copy;
        }
        Iterator& operator+=(difference_type offset) noexcept {
            index_ = static_cast<usize>(static_cast<difference_type>(index_) + offset);
            return *this;
        }
        Iterator& operator-=(difference_type offset) noexcept {
            index_ = static_cast<usize>(static_cast<difference_type>(index_) - offset);
            return *this;
        }
        [[nodiscard]] Iterator operator+(difference_type offset) const noexcept {
            return Iterator{owner_, static_cast<usize>(
                                        static_cast<difference_type>(index_) + offset)};
        }
        [[nodiscard]] Iterator operator-(difference_type offset) const noexcept {
            return Iterator{owner_, static_cast<usize>(
                                        static_cast<difference_type>(index_) - offset)};
        }
        [[nodiscard]] difference_type operator-(const Iterator& other) const noexcept {
            return static_cast<difference_type>(index_) -
                   static_cast<difference_type>(other.index_);
        }
        [[nodiscard]] bool operator==(const Iterator& other) const noexcept {
            return owner_ == other.owner_ && index_ == other.index_;
        }
        [[nodiscard]] bool operator!=(const Iterator& other) const noexcept {
            return !(*this == other);
        }
        [[nodiscard]] auto operator<=>(const Iterator& other) const noexcept {
            return index_ <=> other.index_;
        }

    private:
        template <bool>
        friend class Iterator;
        owner_type* owner_ = nullptr;
        usize index_ = 0;
    };

    using iterator = Iterator<false>;
    using const_iterator = Iterator<true>;

    [[nodiscard]] iterator begin() noexcept { return iterator{this, 0}; }
    [[nodiscard]] const_iterator begin() const noexcept { return const_iterator{this, 0}; }
    [[nodiscard]] iterator end() noexcept { return iterator{this, count_}; }
    [[nodiscard]] const_iterator end() const noexcept { return const_iterator{this, count_}; }

    // Elementwise equality in logical order.
    bool operator==(const Deque& other) const {
        if (size() != other.size()) {
            return false;
        }
        for (usize i = 0; i < size(); ++i) {
            if ((*this)[i] != other[i]) {
                return false;
            }
        }
        return true;
    }
    bool operator!=(const Deque& other) const { return !(*this == other); }

private:
    // head_ + index < 2 * capacity whenever index < count_ <=
    // capacity, so one conditional subtraction wraps (the
    // engine's WrapAround trick). Precondition: capacity > 0.
    [[nodiscard]] usize wrap(usize index) const noexcept {
        const usize cap = buffer_.size();
        return index < cap ? index : index - cap;
    }

    void grow_if_full() {
        if (count_ == buffer_.size()) {
            grow_to(buffer_.empty() ? 8 : buffer_.size() * 2);
        }
    }

    void grow_to(usize needed) {
        usize new_capacity = buffer_.empty() ? 8 : buffer_.size();
        while (new_capacity < needed) {
            new_capacity *= 2;
        }
        std::vector<T> next(new_capacity);
        for (usize i = 0; i < count_; ++i) {
            next[i] = std::move(buffer_[wrap(head_ + i)]);
        }
        buffer_ = std::move(next);
        head_ = 0;
    }

    std::vector<T> buffer_;
    usize head_ = 0;
    usize count_ = 0;
};

} // namespace whale::deque


// ==== dirtree (merged into Array.h) ====

// Dirtree: a path -> value tree in the spirit of the engine's
// TDirectoryTree. Matching rules: ASCII case-insensitive per
// segment, '/' and '\' are the same separator, and leading,
// trailing or repeated separators collapse. Relative paths never
// equal absolute ones. '.' and '..' segments are literal (conform
// paths before calling if you need them resolved).
//
// Directories exist in two flavours: added directories (inserted
// explicitly, they carry values) and implied directories (only
// exist because a descendant was added). Child queries follow the
// engine flag meanings:
//   Recursive       descend into transitive subpaths
//   ImpliedParent   allow querying an implied directory by path
//   ImpliedChildren include implied directories in the results



namespace dirtree {

enum class GetFlags : unsigned {
    None = 0,
    Recursive = 1u,
    ImpliedParent = 2u,
    ImpliedChildren = 4u,
};

[[nodiscard]] inline constexpr GetFlags operator|(GetFlags a, GetFlags b) noexcept {
    return static_cast<GetFlags>(static_cast<unsigned>(a) | static_cast<unsigned>(b));
}
[[nodiscard]] inline constexpr bool has_flag(GetFlags flags, GetFlags flag) noexcept {
    return (static_cast<unsigned>(flags) & static_cast<unsigned>(flag)) != 0;
}

template <typename V>
class DirectoryTree {
    struct Node {
        std::string segment; // display spelling (first insert wins)
        bool added = false;
        std::optional<V> value;
        std::map<std::string, std::unique_ptr<Node>> children; // key: lowercased segment
    };

    struct Normalized {
        bool absolute = false;
        std::vector<std::string> segments; // display spellings
        std::vector<std::string> keys;     // lowercased
    };

    static Normalized normalize(std::string_view path) {
        Normalized out;
        out.absolute = !path.empty() && (path.front() == '/' || path.front() == '\\');
        std::size_t i = 0;
        while (i < path.size()) {
            while (i < path.size() && (path[i] == '/' || path[i] == '\\')) {
                ++i;
            }
            const std::size_t start = i;
            while (i < path.size() && path[i] != '/' && path[i] != '\\') {
                ++i;
            }
            if (i > start) {
                std::string segment{path.substr(start, i - start)};
                std::string key = segment;
                for (char& c : key) {
                    c = chclass::to_lower(c);
                }
                out.segments.push_back(std::move(segment));
                out.keys.push_back(std::move(key));
            }
        }
        return out;
    }

    [[nodiscard]] static std::string child_display_path(const std::string& parent_display,
                                                        const std::string& segment) {
        if (parent_display.empty() || parent_display == "/") {
            return parent_display + segment;
        }
        return parent_display + "/" + segment;
    }

    [[nodiscard]] Node* root_for(bool absolute) {
        return absolute ? absolute_root_.get() : relative_root_.get();
    }
    [[nodiscard]] const Node* root_for(bool absolute) const {
        return absolute ? absolute_root_.get() : relative_root_.get();
    }

    // Walks keys; returns nullptr when a step is missing. When
    // create is true, inserts implied nodes along the way (display
    // spellings come from the normalized path).
    Node* walk(const Normalized& path, bool create) {
        Node* current = root_for(path.absolute);
        if (current == nullptr) {
            if (!create) {
                return nullptr;
            }
            current = make_root(path.absolute);
        }
        for (std::size_t depth = 0; depth < path.keys.size(); ++depth) {
            const std::string& key = path.keys[depth];
            auto it = current->children.find(key);
            if (it == current->children.end()) {
                if (!create) {
                    return nullptr;
                }
                auto node = std::make_unique<Node>();
                node->segment = path.segments[depth];
                Node* raw = node.get();
                current->children.emplace(key, std::move(node));
                current = raw;
            } else {
                current = it->second.get();
            }
        }
        return current;
    }

    [[nodiscard]] const Node* walk(const Normalized& path, bool create) const {
        (void)create; // const walks never create
        const Node* current = root_for(path.absolute);
        if (current == nullptr) {
            return nullptr;
        }
        for (const std::string& key : path.keys) {
            const auto it = current->children.find(key);
            if (it == current->children.end()) {
                return nullptr;
            }
            current = it->second.get();
        }
        return current;
    }

    Node* make_root(bool absolute) {
        auto node = std::make_unique<Node>();
        node->segment = absolute ? "/" : "";
        Node* raw = node.get();
        if (absolute) {
            absolute_root_ = std::move(node);
        } else {
            relative_root_ = std::move(node);
        }
        return raw;
    }

    static void collect_children(const Node* node, const std::string& prefix, bool recursive,
                                 bool include_implied, std::vector<std::string>& out) {
        for (const auto& [key, child] : node->children) {
            (void)key;
            const std::string child_path = child_display_path(prefix, child->segment);
            const bool reportable = child->added || include_implied;
            if (reportable) {
                out.push_back(child_path);
            }
            if (recursive) {
                collect_children(child.get(), child_path, recursive, include_implied, out);
            }
        }
    }

    static void collect_all(const Node* node, const std::string& prefix,
                            std::vector<std::string>& out) {
        for (const auto& entry : node->children) {
            const Node& child = *entry.second;
            const std::string child_path = child_display_path(prefix, child.segment);
            if (child.added) {
                out.push_back(child_path);
            }
            collect_all(&child, child_path, out);
        }
    }

    static bool prune(Node* node) {
        // Returns true when node became empty (unadded, childless).
        for (auto it = node->children.begin(); it != node->children.end();) {
            if (prune(it->second.get())) {
                it = node->children.erase(it);
            } else {
                ++it;
            }
        }
        return !node->added && node->children.empty();
    }

public:
    DirectoryTree() = default;
    DirectoryTree(const DirectoryTree&) = delete;
    DirectoryTree& operator=(const DirectoryTree&) = delete;
    DirectoryTree(DirectoryTree&&) noexcept = default;
    DirectoryTree& operator=(DirectoryTree&&) noexcept = default;

    // Inserts (or returns the existing) value at path, creating
    // implied ancestors. Returns the stored value.
    V& find_or_add(std::string_view path) {
        const Normalized normalized = normalize(path);
        Node* node = walk(normalized, true);
        if (!node->added) {
            node->added = true;
            node->value = V{};
            ++size_;
        }
        return *node->value;
    }

    // Inserts only when absent; returns true when newly added.
    bool add(std::string_view path, const V& value) {
        const Normalized normalized = normalize(path);
        Node* node = walk(normalized, true);
        if (node->added) {
            return false;
        }
        node->added = true;
        node->value = value;
        ++size_;
        return true;
    }

    [[nodiscard]] V* find(std::string_view path) {
        Node* node = walk(normalize(path), false);
        return (node != nullptr && node->added) ? &*node->value : nullptr;
    }
    [[nodiscard]] const V* find(std::string_view path) const {
        const Node* node = walk(normalize(path), false);
        return (node != nullptr && node->added) ? &*node->value : nullptr;
    }

    // Explicitly added, or present at all (added or implied).
    [[nodiscard]] bool contains(std::string_view path) const {
        const Node* node = walk(normalize(path), false);
        return node != nullptr && node->added;
    }
    [[nodiscard]] bool contains_implied(std::string_view path) const {
        return walk(normalize(path), false) != nullptr;
    }

    // Removes the value at path (returns false when not added);
    // ancestors that become childless implied dirs are pruned.
    bool remove(std::string_view path) {
        const Normalized normalized = normalize(path);
        Node* node = walk(normalized, false);
        if (node == nullptr || !node->added) {
            return false;
        }
        node->added = false;
        node->value.reset();
        --size_;
        Node* root = root_for(normalized.absolute);
        if (root != nullptr) {
            prune(root);
        }
        return true;
    }

    // Full display paths of children of the given directory.
    // An implied parent needs ImpliedParent to report anything;
    // a missing directory reports nothing either way.
    [[nodiscard]] std::vector<std::string> children(std::string_view path, GetFlags flags) const {
        const Normalized normalized = normalize(path);
        const Node* node = walk(normalized, false);
        if (node == nullptr) {
            return {};
        }
        if (!node->added && !has_flag(flags, GetFlags::ImpliedParent)) {
            return {};
        }
        std::string prefix;
        if (normalized.absolute) {
            prefix = "/";
        }
        for (const std::string& segment : normalized.segments) {
            prefix = child_display_path(prefix, segment);
        }
        // Display bases follow the requested path's own spelling
        // normalized to '/' separators (root handled above).
        std::vector<std::string> out;
        collect_children(node, prefix, has_flag(flags, GetFlags::Recursive),
                         has_flag(flags, GetFlags::ImpliedChildren), out);
        return out;
    }

    // Every added path in the tree, sorted by normalized order.
    [[nodiscard]] std::vector<std::string> all_paths() const {
        std::vector<std::string> out;
        if (relative_root_ != nullptr) {
            collect_all(relative_root_.get(), "", out);
        }
        if (absolute_root_ != nullptr) {
            collect_all(absolute_root_.get(), "/", out);
        }
        return out;
    }

    [[nodiscard]] std::size_t size() const { return size_; }
    [[nodiscard]] bool empty() const { return size_ == 0; }

    void clear() {
        relative_root_.reset();
        absolute_root_.reset();
        size_ = 0;
    }

private:
    std::unique_ptr<Node> relative_root_;
    std::unique_ptr<Node> absolute_root_;
    std::size_t size_ = 0;
};

} // namespace whale::dirtree


// ==== mru (merged into Array.h) ====

// Mru: a most-recently-used array in the spirit of the engine's
// TMRUArray. Index 0 is the most recent item, the back is the
// least recent, and a size cap (0 = unlimited) culls from the
// back after every insertion.
//
// Semantics carried over from the engine version, quirks and
// all:
//  - add() appends, then SWAPS the new item with the item at
//    index 0 (it does not shift-insert): the previous front item
//    lands at the new item's old tail slot.
//  - add_zeroed(count) appends count defaults, then swaps the
//    first of them with index 0; the rest stay at the tail (and
//    are culled first when over the cap).
//  - add_unique() removes the FIRST existing copy, then inserts
//    at index 0 shifting the rest.
//  - All three return 0 (the front index the item moved to).
//  - cull() drops back items while size exceeds the cap.
//
// Own deviations, documented:
//  - set_max_items() culls immediately (the engine's public
//    MaxItems field only takes effect on the next mutation).
//  - add_zeroed(0) is a no-op (the engine would still swap the
//    tail item to the front).
//  - The cap/contents are encapsulated (max_items(), values())
//    instead of inherited public array access; element equality
//    is required only by the unique/lookup helpers.



namespace mru {

template <typename T>
class MruArray {
public:
    using value_type = T;

    explicit MruArray(usize max_items = 0) noexcept : max_items_(max_items) {}

    [[nodiscard]] usize max_items() const noexcept { return max_items_; }
    // Sets the cap and culls to it right away (0 = unlimited).
    void set_max_items(usize max_items) {
        max_items_ = max_items;
        cull();
    }

    [[nodiscard]] bool empty() const noexcept { return values_.empty(); }
    [[nodiscard]] usize size() const noexcept { return values_.size(); }
    [[nodiscard]] usize capacity() const noexcept { return values_.capacity(); }
    void reserve(usize count) { values_.reserve(count); }
    void clear() noexcept { values_.clear(); }

    // Appends item, swaps it to the front, culls. Returns 0.
    usize add(const T& item) {
        values_.push_back(item);
        const usize idx = values_.size() - 1;
        std::swap(values_[idx], values_[0]);
        cull();
        return 0;
    }

    usize add(T&& item) {
        values_.push_back(std::move(item));
        const usize idx = values_.size() - 1;
        std::swap(values_[idx], values_[0]);
        cull();
        return 0;
    }

    // Appends count default items, swaps the first to the front,
    // culls. Returns 0. Count 0 is a no-op.
    usize add_zeroed(usize count = 1) {
        if (count == 0) {
            return 0;
        }
        const usize first_new = values_.size();
        values_.resize(values_.size() + count);
        std::swap(values_[first_new], values_[0]);
        cull();
        return 0;
    }

    // Removes the first existing copy of item (if any), inserts
    // item at the front, culls. Returns 0.
    usize add_unique(const T& item) {
        if (const std::optional<usize> existing = find_index(item)) {
            values_.erase(values_.begin() + static_cast<std::ptrdiff_t>(*existing));
        }
        values_.insert(values_.begin(), item);
        cull();
        return 0;
    }

    // Whale addition: promotes an existing item to the front by
    // swapping it with index 0 (the same move add() performs).
    // False when absent.
    bool promote(const T& item) {
        const std::optional<usize> existing = find_index(item);
        if (!existing.has_value()) {
            return false;
        }
        std::swap(values_[*existing], values_[0]);
        return true;
    }

    // Drops least-recent items from the back until within cap.
    void cull() {
        if (max_items_ == 0) {
            return;
        }
        while (values_.size() > max_items_) {
            values_.pop_back();
        }
    }

    // Removes the first copy of item. True when removed.
    bool remove(const T& item) {
        const std::optional<usize> existing = find_index(item);
        if (!existing.has_value()) {
            return false;
        }
        values_.erase(values_.begin() + static_cast<std::ptrdiff_t>(*existing));
        return true;
    }

    // Whale addition: removes every copy, returning the count.
    usize remove_all(const T& item) {
        const usize before = values_.size();
        values_.erase(std::remove(values_.begin(), values_.end(), item), values_.end());
        return before - values_.size();
    }

    [[nodiscard]] std::optional<usize> find_index(const T& item) const {
        const auto it = std::find(values_.begin(), values_.end(), item);
        if (it == values_.end()) {
            return std::nullopt;
        }
        return static_cast<usize>(it - values_.begin());
    }
    [[nodiscard]] bool contains(const T& item) const {
        return find_index(item).has_value();
    }

    [[nodiscard]] T* most_recent() noexcept {
        return values_.empty() ? nullptr : &values_.front();
    }
    [[nodiscard]] const T* most_recent() const noexcept {
        return values_.empty() ? nullptr : &values_.front();
    }
    [[nodiscard]] T* least_recent() noexcept {
        return values_.empty() ? nullptr : &values_.back();
    }
    [[nodiscard]] const T* least_recent() const noexcept {
        return values_.empty() ? nullptr : &values_.back();
    }

    [[nodiscard]] T* at(usize index) noexcept {
        return index < values_.size() ? &values_[index] : nullptr;
    }
    [[nodiscard]] const T* at(usize index) const noexcept {
        return index < values_.size() ? &values_[index] : nullptr;
    }
    // Precondition: index in range.
    T& operator[](usize index) noexcept { return values_[index]; }
    const T& operator[](usize index) const noexcept { return values_[index]; }

    [[nodiscard]] const std::vector<T>& values() const noexcept { return values_; }

    bool operator==(const MruArray&) const = default;

    auto begin() noexcept { return values_.begin(); }
    auto begin() const noexcept { return values_.begin(); }
    auto end() noexcept { return values_.end(); }
    auto end() const noexcept { return values_.end(); }

private:
    std::vector<T> values_;
    usize max_items_ = 0;
};

} // namespace whale::mru


// ==== reviter (merged into Array.h) ====

// Reviter: iterate a bidirectional range backwards, in the spirit
// of the engine's ReverseIterate adapter:
//
//   for (int& value : reversed(values)) { value *= 2; }
//
// The container must outlive the adapter and must not change size
// during iteration, but its elements may be modified. The adapter
// is a non-owning view: copying or moving it is disabled, exactly
// so it cannot accidentally outlive the intended loop.



namespace reviter {

template <typename Range>
class Reversed {
public:
    explicit Reversed(Range&& range) : range_(range) {}

    Reversed(const Reversed&) = delete;
    Reversed& operator=(const Reversed&) = delete;
    Reversed(Reversed&&) = delete;
    Reversed& operator=(Reversed&&) = delete;

    [[nodiscard]] auto begin() const { return std::ranges::rbegin(range_); }
    [[nodiscard]] auto end() const { return std::ranges::rend(range_); }

    // Reverse-iterator difference type is the range's own.
    [[nodiscard]] std::size_t size() const
        requires std::ranges::sized_range<Range>
    {
        return std::ranges::size(range_);
    }

private:
    std::remove_reference_t<Range>& range_;
};

// Wraps range so begin()/end() walk it backwards. Range must be a
// bidirectional range (std::ranges::bidirectional_range).
template <typename Range>
    requires std::ranges::bidirectional_range<std::remove_reference_t<Range>>
[[nodiscard]] Reversed<Range> reversed(Range&& range) {
    return Reversed<Range>{std::forward<Range>(range)};
}

// Pointer-range overload in the spirit of the engine's reverse
// pointer iterator: walks [first, last) backwards without needing
// a container object.
template <typename T>
class ReversedPointers {
public:
    ReversedPointers(T* first, T* last) : first_(first), last_(last) {}

    ReversedPointers(const ReversedPointers&) = delete;
    ReversedPointers& operator=(const ReversedPointers&) = delete;
    ReversedPointers(ReversedPointers&&) = delete;
    ReversedPointers& operator=(ReversedPointers&&) = delete;

    [[nodiscard]] auto begin() const { return std::reverse_iterator<T*>{last_}; }
    [[nodiscard]] auto end() const { return std::reverse_iterator<T*>{first_}; }
    [[nodiscard]] std::size_t size() const noexcept {
        return static_cast<std::size_t>(last_ - first_);
    }

private:
    T* first_;
    T* last_;
};

template <typename T>
[[nodiscard]] ReversedPointers<T> reversed_pointers(T* first, T* last) {
    return ReversedPointers<T>{first, last};
}

} // namespace whale::reviter


// ==== carousel (merged into Array.h) ====

// Carousel: a fixed-capacity ring buffer with oldest-first traversal.
//
// Elements are stored in a slot ring; the logical order (index 0 = oldest)
// is independent of where the ring currently starts. Two ways to add:
//
//  - offer(value): appends only while there is room; returns false (and
//    changes nothing) when full, for producers that must not lose data.
//  - force(value): always appends, evicting the oldest element when full,
//    for newest-wins streams like history rings and telemetry.
//
// take_front() removes and returns the oldest element. Degenerate
// directions are clean no-ops: a zero-capacity buffer refuses or discards
// everything, and at()/front()/back() answer nullptr rather than throwing.



namespace carousel {

template <typename T>
class RingBuffer {
public:
    explicit RingBuffer(usize capacity = 0) : slots_(capacity) {}

    [[nodiscard]] usize size() const { return count_; }
    [[nodiscard]] usize capacity() const { return slots_.size(); }
    [[nodiscard]] bool empty() const { return count_ == 0; }
    [[nodiscard]] bool full() const { return count_ == slots_.size(); }

    // Appends when there is room. False (unchanged) when full.
    bool offer(T value) {
        if (full()) {
            return false;
        }
        slots_[tail_index()] = std::move(value);
        ++count_;
        return true;
    }

    // Appends, evicting the oldest element when full. A zero-capacity
    // buffer discards the value.
    void force(T value) {
        if (slots_.empty()) {
            return;
        }
        if (full()) {
            slots_[head_] = std::move(value);
            head_ = next_index(head_);
            return;
        }
        slots_[tail_index()] = std::move(value);
        ++count_;
    }

    // Removes and returns the oldest element, if any.
    std::optional<T> take_front() {
        if (empty()) {
            return std::nullopt;
        }
        std::optional<T> value = std::move(slots_[head_]);
        slots_[head_] = std::nullopt;
        head_ = next_index(head_);
        --count_;
        if (count_ == 0) {
            head_ = 0;
        }
        return value;
    }

    [[nodiscard]] const T* front() const { return at(0); }
    [[nodiscard]] const T* back() const { return count_ == 0 ? nullptr : at(count_ - 1); }

    // Logical access: index 0 is the oldest element. nullptr out of range.
    [[nodiscard]] const T* at(usize logical_index) const {
        if (logical_index >= count_) {
            return nullptr;
        }
        const usize slot = (head_ + logical_index) % slots_.size();
        return slots_[slot].has_value() ? &slots_[slot].value() : nullptr;
    }

    void clear() {
        for (std::optional<T>& slot : slots_) {
            slot = std::nullopt;
        }
        head_ = 0;
        count_ = 0;
    }

    // Snapshot in logical (oldest-first) order.
    [[nodiscard]] std::vector<T> linearize() const {
        std::vector<T> out;
        out.reserve(count_);
        for (usize index = 0; index < count_; ++index) {
            if (const T* value = at(index); value != nullptr) {
                out.push_back(*value);
            }
        }
        return out;
    }

private:
    [[nodiscard]] usize next_index(usize index) const { return (index + 1) % slots_.size(); }
    [[nodiscard]] usize tail_index() const { return (head_ + count_) % slots_.size(); }

    std::vector<std::optional<T>> slots_;
    usize head_ = 0;
    usize count_ = 0;
};

} // namespace whale::carousel


// ==== lru (merged into Array.h) ====

// Lru: a fixed-capacity cache that evicts the least-recently-used entry.
//
// put() inserts or updates (an update also refreshes recency); get()
// returns a copy and refreshes; peek()/contains() look without touching
// recency. When an insert would exceed capacity the least-recently-used
// key is evicted first. Capacity 0 stores nothing. Iteration order is
// most- to least-recently-used via keys_mru_to_lru().
//
// Backed by a recency list plus a hash index (average O(1) per op).
// Single-threaded, like the rest of the engine's core containers.



namespace lru {

template <typename K, typename V, typename Hash = std::hash<K>>
class LruCache {
    using EntryList = std::list<std::pair<K, V>>;

public:
    explicit LruCache(usize capacity = 0) : capacity_(capacity) {}

    [[nodiscard]] usize size() const { return index_.size(); }
    [[nodiscard]] usize capacity() const { return capacity_; }
    [[nodiscard]] bool empty() const { return index_.empty(); }
    [[nodiscard]] bool full() const { return capacity_ == 0 || index_.size() >= capacity_; }

    // Copy of the value with recency refreshed; nullopt on a miss.
    [[nodiscard]] std::optional<V> get(const K& key) {
        auto it = index_.find(key);
        if (it == index_.end()) {
            return std::nullopt;
        }
        touch(it->second);
        return it->second->second;
    }

    // Non-touching lookup (recency unchanged).
    [[nodiscard]] std::optional<V> peek(const K& key) const {
        auto it = index_.find(key);
        if (it == index_.end()) {
            return std::nullopt;
        }
        return it->second->second;
    }

    [[nodiscard]] bool contains(const K& key) const { return index_.find(key) != index_.end(); }

    // Inserts or updates; updates refresh recency. Insertion evicts the
    // least-recently-used entry when at capacity. A zero-capacity cache
    // stores nothing.
    void put(K key, V value) {
        if (capacity_ == 0) {
            return;
        }
        auto it = index_.find(key);
        if (it != index_.end()) {
            it->second->second = std::move(value);
            touch(it->second);
            return;
        }
        if (index_.size() >= capacity_) {
            const auto victim = entries_.back().first;
            index_.erase(victim);
            entries_.pop_back();
        }
        entries_.push_front(std::pair<K, V>{std::move(key), std::move(value)});
        index_.emplace(entries_.front().first, entries_.begin());
    }

    bool erase(const K& key) {
        auto it = index_.find(key);
        if (it == index_.end()) {
            return false;
        }
        entries_.erase(it->second);
        index_.erase(it);
        return true;
    }

    void clear() {
        entries_.clear();
        index_.clear();
    }

    // Keys ordered most- to least-recently-used.
    [[nodiscard]] std::vector<K> keys_mru_to_lru() const {
        std::vector<K> keys;
        keys.reserve(entries_.size());
        for (const auto& entry : entries_) {
            keys.push_back(entry.first);
        }
        return keys;
    }

private:
    using Iterator = typename EntryList::iterator;

    void touch(Iterator it) { entries_.splice(entries_.begin(), entries_, it); }

    usize capacity_ = 0;
    EntryList entries_; // front = most recently used
    std::unordered_map<K, Iterator, Hash> index_;
};

} // namespace whale::lru


// ==== strideview (merged into Array.h) ====

// Strideview: a view like std::span but with a flexible byte
// stride between elements, in the spirit of the engine's
// TStridedView. It lets one function walk the same field across
// differently laid-out records, project a member out of a struct
// array, or read the base subobjects of a derived array.
//
// Rules carried over from the engine version:
//  - The stride is in BYTES, must be >= 0 and a multiple of
//    alignof(T); stride 0 is legal and duplicates one element
//    across the whole range.
//  - operator[] keeps the engine's range precondition.
//
// Own deviations, documented:
//  - try_create() validates stride/alignment/nullability and
//    returns std::nullopt instead of asserting in the ctor.
//  - at(index) is the fail-safe accessor returning nullptr out
//    of range; element_at_unchecked() names the engine's
//    unchecked lane explicitly.
//  - The iterator also supports +/- and difference (random
//    access by index) beyond the engine's forward iterator.



namespace strideview {

template <typename T>
class StridedView {
public:
    using element_type = T;
    using size_type = usize;
    using difference_type = std::ptrdiff_t;

    StridedView() noexcept = default;

    // Precondition: stride_bytes is a multiple of alignof(T), and
    // first is non-null when count > 0. Prefer try_create() when
    // the values come from untrusted input.
    StridedView(usize stride_bytes, T* first, usize count) noexcept
        : first_(first), stride_(stride_bytes), count_(count) {}

    // Converting view (e.g. mutable -> const elements), keeping
    // stride and count; an empty source yields a null data lane.
    template <typename U>
        requires std::is_convertible_v<U*, T*>
    StridedView(const StridedView<U>& other) noexcept
        : stride_(other.stride_bytes()), count_(other.size()) {
        first_ = other.size() == 0 ? nullptr
                                   : static_cast<T*>(&other.element_at_unchecked(0));
    }

    // Validated construction: stride must preserve alignment
    // (stride 0 allowed) and a positive count needs storage.
    [[nodiscard]] static std::optional<StridedView> try_create(usize stride_bytes, T* first,
                                                               usize count) noexcept {
        if (stride_bytes % alignof(std::remove_const_t<T>) != 0) {
            return std::nullopt;
        }
        if (count > 0 && first == nullptr) {
            return std::nullopt;
        }
        return StridedView{stride_bytes, first, count};
    }

    [[nodiscard]] bool empty() const noexcept { return count_ == 0; }
    [[nodiscard]] usize size() const noexcept { return count_; }
    [[nodiscard]] usize stride_bytes() const noexcept { return stride_; }
    [[nodiscard]] bool is_valid_index(usize index) const noexcept { return index < count_; }

    // Unchecked lane: index must be in range (or the view empty
    // with index 0 never dereferenced by the caller).
    [[nodiscard]] T& element_at_unchecked(usize index) const noexcept {
        using byte_type = std::conditional_t<std::is_const_v<T>, const unsigned char,
                                             unsigned char>;
        auto* bytes = reinterpret_cast<byte_type*>(first_);
        return *reinterpret_cast<T*>(bytes + index * stride_);
    }

    // Precondition: index in range.
    T& operator[](usize index) const noexcept { return element_at_unchecked(index); }

    // Fail-safe lane: nullptr when index is out of range.
    [[nodiscard]] T* at(usize index) const noexcept {
        return index < count_ ? &element_at_unchecked(index) : nullptr;
    }

    // Pointer to element i, or nullptr when out of range. For a
    // zero-stride view every in-range index returns the same lane.
    [[nodiscard]] T* data_at(usize index) const noexcept { return at(index); }

    class iterator {
    public:
        using iterator_category = std::random_access_iterator_tag;
        using value_type = std::remove_const_t<T>;
        using difference_type = std::ptrdiff_t;
        using pointer = T*;
        using reference = T&;

        iterator() noexcept = default;
        iterator(const StridedView* owner, difference_type index) noexcept
            : owner_(owner), index_(index) {}

        [[nodiscard]] T& operator*() const noexcept {
            return owner_->element_at_unchecked(static_cast<usize>(index_));
        }
        [[nodiscard]] T* operator->() const noexcept {
            return &owner_->element_at_unchecked(static_cast<usize>(index_));
        }
        T& operator[](difference_type offset) const noexcept {
            return owner_->element_at_unchecked(static_cast<usize>(index_ + offset));
        }

        iterator& operator++() noexcept {
            ++index_;
            return *this;
        }
        iterator operator++(int) noexcept {
            iterator copy = *this;
            ++index_;
            return copy;
        }
        iterator& operator--() noexcept {
            --index_;
            return *this;
        }
        iterator operator--(int) noexcept {
            iterator copy = *this;
            --index_;
            return copy;
        }
        iterator& operator+=(difference_type offset) noexcept {
            index_ += offset;
            return *this;
        }
        iterator& operator-=(difference_type offset) noexcept {
            index_ -= offset;
            return *this;
        }
        [[nodiscard]] iterator operator+(difference_type offset) const noexcept {
            return iterator{owner_, index_ + offset};
        }
        [[nodiscard]] iterator operator-(difference_type offset) const noexcept {
            return iterator{owner_, index_ - offset};
        }
        [[nodiscard]] difference_type operator-(const iterator& other) const noexcept {
            return index_ - other.index_;
        }
        [[nodiscard]] bool operator==(const iterator&) const noexcept = default;
        [[nodiscard]] auto operator<=>(const iterator&) const noexcept = default;

    private:
        const StridedView* owner_ = nullptr;
        difference_type index_ = 0;
    };

    [[nodiscard]] iterator begin() const noexcept { return iterator{this, 0}; }
    [[nodiscard]] iterator end() const noexcept {
        return iterator{this, static_cast<difference_type>(count_)};
    }

private:
    T* first_ = nullptr;
    usize stride_ = 0;
    usize count_ = 0;
};

// Manual factory (stride, first element, count).
template <typename T>
[[nodiscard]] StridedView<T> make_strided_view(usize stride_bytes, T* first, usize count) {
    return StridedView<T>{stride_bytes, first, count};
}

template <typename T>
[[nodiscard]] std::optional<StridedView<T>> try_make_strided_view(usize stride_bytes, T* first,
                                                                  usize count) noexcept {
    return StridedView<T>::try_create(stride_bytes, first, count);
}

// Contiguous range viewed at its natural element stride.
template <typename R>
    requires std::ranges::contiguous_range<R>
[[nodiscard]] auto strided_view(R&& range) {
    using element = std::remove_reference_t<decltype(*std::ranges::begin(range))>;
    return StridedView<element>{sizeof(std::remove_const_t<element>), std::ranges::data(range),
                                std::ranges::size(range)};
}

// Member projection: view of one field across a struct range.
// &(range[0].*member) is only formed when the range is non-empty.
template <typename R, typename S, typename M>
    requires std::ranges::contiguous_range<R> &&
             (!std::is_const_v<std::remove_reference_t<R>>)
[[nodiscard]] StridedView<M> member_view(R&& range, M S::*member) {
    if (std::ranges::empty(range)) {
        return StridedView<M>{sizeof(S), nullptr, 0};
    }
    return StridedView<M>{sizeof(S),
                          &(std::ranges::data(range)[0].*member),
                          std::ranges::size(range)};
}

template <typename R, typename S, typename M>
    requires std::ranges::contiguous_range<const R>
[[nodiscard]] StridedView<const M> member_view(const R& range, M S::*member) {
    if (std::ranges::empty(range)) {
        return StridedView<const M>{sizeof(S), nullptr, 0};
    }
    return StridedView<const M>{sizeof(S),
                                &(std::ranges::data(range)[0].*member),
                                std::ranges::size(range)};
}

// Base-class view over a derived array (stride sizeof(Derived);
// the base subobject lane is the element start).
template <typename B, typename D>
    requires std::is_base_of_v<B, D>
[[nodiscard]] StridedView<B> base_view(std::span<D> derived) noexcept {
    return StridedView<B>{sizeof(D), derived.empty() ? nullptr : &derived.front(),
                          derived.size()};
}

template <typename B, typename D>
    requires std::is_base_of_v<B, D>
[[nodiscard]] StridedView<const B> base_view(std::span<const D> derived) noexcept {
    return StridedView<const B>{sizeof(D), derived.empty() ? nullptr : &derived.front(),
                                derived.size()};
}

} // namespace whale::strideview


// ==== enumerate (merged into Array.h) ====

// Enumerate: range-for with an index. indexed(container) yields
// IndexedRef values whose operator* gives the element (mutable for
// mutable containers) and index() gives the position:
//
//   for (auto item : indexed(values)) {
//       use(item.index(), *item);
//   }
//
// indices(n) and stepped(first, past_end, step) iterate plain i64
// values the same way (step 0 yields an empty range; negative steps
// count down while current > past_end).



namespace enumerate {

template <typename T>
struct IndexedRef {
    T* element = nullptr;
    i64 idx = 0;

    [[nodiscard]] i64 index() const noexcept { return idx; }
    [[nodiscard]] T& operator*() const noexcept { return *element; }
    [[nodiscard]] T* operator->() const noexcept { return element; }

    [[nodiscard]] operator IndexedRef<const T>() const noexcept {
        return IndexedRef<const T>{element, idx};
    }
};

namespace detail {

template <typename Iterator>
struct EnumIter {
    Iterator it{};
    i64 idx = 0;

    using element_type = std::remove_reference_t<decltype(*std::declval<Iterator&>())>;

    [[nodiscard]] IndexedRef<element_type> operator*() const {
        return IndexedRef<element_type>{&(*it), idx};
    }
    EnumIter& operator++() {
        ++it;
        ++idx;
        return *this;
    }
    template <typename End>
    [[nodiscard]] bool operator!=(const End& end) const {
        return it != end;
    }
    [[nodiscard]] bool operator==(const EnumIter& other) const {
        return it == other.it && idx == other.idx;
    }
};

} // namespace detail

template <typename Range>
struct EnumerateRange {
    Range& range;

    [[nodiscard]] auto begin() const {
        return detail::EnumIter<decltype(std::begin(range))>{std::begin(range), 0};
    }
    [[nodiscard]] auto end() const { return std::end(range); }
    [[nodiscard]] auto size() const { return std::size(range); }
};

template <typename Range>
[[nodiscard]] auto indexed(Range&& range) {
    using Ref = std::remove_reference_t<Range>&;
    return EnumerateRange<Ref>{range};
}

// Integer range yielding first, first+step, ... while strictly
// before past_end in the step direction.
struct SteppedRange {
    i64 first = 0;
    i64 past_end = 0;
    i64 step = 1;

    struct Iter {
        i64 current = 0;
        i64 past = 0;
        i64 step = 1;
        i64 idx = 0;

        [[nodiscard]] bool done() const noexcept {
            if (step > 0) {
                return current >= past;
            }
            if (step < 0) {
                return current <= past;
            }
            return true; // step 0: empty by definition
        }
        [[nodiscard]] IndexedRef<i64> operator*() const noexcept {
            return IndexedRef<i64>{const_cast<i64*>(&current), idx};
        }
        Iter& operator++() noexcept {
            current += step;
            ++idx;
            return *this;
        }
        [[nodiscard]] bool operator!=(const Iter& other) const noexcept { return !done() || other.done() ? done() != other.done() : current != other.current; }
        [[nodiscard]] bool operator==(const Iter& other) const noexcept { return !(*this != other); }
    };

    [[nodiscard]] Iter begin() const noexcept { return Iter{first, past_end, step, 0}; }
    [[nodiscard]] Iter end() const noexcept { return Iter{past_end, past_end, step, 0}; }
    [[nodiscard]] bool empty() const noexcept { return begin() == end(); }
};

[[nodiscard]] inline SteppedRange indices(i64 count) noexcept {
    return SteppedRange{0, count > 0 ? count : 0, 1};
}

[[nodiscard]] inline SteppedRange stepped(i64 first, i64 past_end, i64 step) noexcept {
    return SteppedRange{first, past_end, step};
}

} // namespace whale::enumerate


} // namespace whale
