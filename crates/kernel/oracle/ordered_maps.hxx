#pragma once
#include <NCollection_DataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_Map.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Shape.hxx>
// Maps that are walked in the order in which things came in; the last one takes the place of one that is removed. That is
// the order of the port. For ordered_offset.py.
template <class V> struct OrderedDataMap : NCollection_DataMap<TopoDS_Shape, V, TopTools_ShapeMapHasher> {
  using Base = NCollection_DataMap<TopoDS_Shape, V, TopTools_ShapeMapHasher>;
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> keys;
  OrderedDataMap() = default;
  template <class A> OrderedDataMap(int n, const A &a) : Base(n, a) {}
  OrderedDataMap(const OrderedDataMap &o) : Base(o), keys(o.keys) {}
  OrderedDataMap &operator=(const OrderedDataMap &o) { Base::Assign(o); keys = o.keys; return *this; }
  OrderedDataMap &Assign(const OrderedDataMap &o) { return *this = o; }
  bool Bind(const TopoDS_Shape &k, const V &v) { keys.Add(k); return Base::Bind(k, v); }
  V *Bound(const TopoDS_Shape &k, const V &v) { keys.Add(k); return Base::Bound(k, v); }
  bool UnBind(const TopoDS_Shape &k) { keys.RemoveKey(k); return Base::UnBind(k); }
  void Clear(bool b = false) { keys.Clear(b); Base::Clear(b); }
  template <class A> void Clear(const occ::handle<A> &a) { keys.Clear(); Base::Clear(a); }
  struct Iterator {
    OrderedDataMap *m = nullptr;
    int i = 1;
    Iterator() = default;
    Iterator(const OrderedDataMap &x) : m(const_cast<OrderedDataMap *>(&x)) {}
    void Initialize(const OrderedDataMap &x) { m = const_cast<OrderedDataMap *>(&x); i = 1; }
    bool More() const { return m && i <= m->keys.Extent(); }
    void Next() { ++i; }
    const TopoDS_Shape &Key() const { return m->keys(i); }
    const V &Value() const { return m->Find(Key()); }
    V &ChangeValue() const { return m->ChangeFind(Key()); }
  };
};
struct OrderedMap : NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> {
  using Base = NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher>;
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> keys;
  OrderedMap() = default;
  template <class A> OrderedMap(int n, const A &a) : Base(n, a) {}
  OrderedMap(const OrderedMap &o) : Base(o), keys(o.keys) {}
  OrderedMap &operator=(const OrderedMap &o) { Base::Assign(o); keys = o.keys; return *this; }
  OrderedMap &Assign(const OrderedMap &o) { return *this = o; }
  bool Add(const TopoDS_Shape &k) { keys.Add(k); return Base::Add(k); }
  bool Remove(const TopoDS_Shape &k) { keys.RemoveKey(k); return Base::Remove(k); }
  void Clear(bool b = false) { keys.Clear(b); Base::Clear(b); }
  template <class A> void Clear(const occ::handle<A> &a) { keys.Clear(); Base::Clear(a); }
  struct Iterator {
    const OrderedMap *m = nullptr;
    int i = 1;
    Iterator() = default;
    Iterator(const OrderedMap &x) : m(&x) {}
    void Initialize(const OrderedMap &x) { m = &x; i = 1; }
    bool More() const { return m && i <= m->keys.Extent(); }
    void Next() { ++i; }
    const TopoDS_Shape &Value() const { return m->keys(i); }
    const TopoDS_Shape &Key() const { return m->keys(i); }
  };
};
