/// @file CRingBuffer.h
/// @brief Implementation of the ring buffer template.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_RING_BUFFER_H
#define C_RING_BUFFER_H

#include <assert.h>

template<typename tType, int iCapacity> class CRingBuffer
{
public:
#ifdef UNIT_TESTS
  template<typename tType, int iCapacity> friend class CRingBufferAccessor;
#endif // UNIT_TESTS

  void Add(const tType& ktrElement);
  void Clear();
  int Capacity();
  int Size();
  tType& operator()(int iIndex);
  const tType& operator()(int iIndex) const;
  CRingBuffer<tType, iCapacity>& operator=(const CRingBuffer<tType, iCapacity>& korOther);

protected:

private:
  const int kiCapacity_ { iCapacity };
  int iLast_ { -1 };
  int iSize_ { 0 };
  tType atData_[iCapacity];
};

template<typename tType, int iCapacity>
void CRingBuffer<tType, iCapacity>::Add(const tType& ktrElement)
{
  if (iSize_ < kiCapacity_)
  {
    ++iSize_;
    ++iLast_;
    atData_[iLast_] = ktrElement;
  }
  else
  {
    ++iLast_;
    iLast_ %= kiCapacity_;
    atData_[iLast_] = ktrElement;
  }
}

template<typename tType, int iCapacity>
void CRingBuffer<tType, iCapacity>::Clear()
{
  iLast_ = -1;
  iSize_ = 0;
}

template<typename tType, int iCapacity>
int CRingBuffer<tType, iCapacity>::Capacity()
{
  return kiCapacity_;
}

template<typename tType, int iCapacity>
int CRingBuffer<tType, iCapacity>::Size()
{
  return iSize_;
}

template<typename tType, int iCapacity>
tType& CRingBuffer<tType, iCapacity>::operator()(int iIndex)
{
  assert((iIndex > -1) && (iIndex < iSize_) && (iSize_ > 0));

  int iSourceIndex;
  
  if (iSize_ > 0)
  {
    iSourceIndex = (iLast_ + iIndex + 1) % iSize_;
  }
  else
  {
    iSourceIndex = 0;
  }

  return atData_[iSourceIndex];
}

template<typename tType, int iCapacity>
CRingBuffer<tType, iCapacity>& CRingBuffer<tType, iCapacity>::operator=(const CRingBuffer<tType, iCapacity>& korOther)
{
  iLast_ = korOther.iLast_;
  iSize_ = korOther.iSize_;

  for (int iIndex = 0; iIndex < iCapacity; ++iIndex)
  {
    atData_[iIndex] = korOther.atData_[iIndex];
  }

  return *this;
}

template<typename tType, int iCapacity>
const tType& CRingBuffer<tType, iCapacity>::operator()(int iIndex) const
{
  assert((iIndex > -1) && (iIndex < iSize_) && (iSize_ > 0));
  
  int iSourceIndex;

  if (iSize_ > 0)
  {
    iSourceIndex = (iLast_ + iIndex + 1) % iSize_;
  }
  else
  {
    iSourceIndex = 0;
  }

  return atData_[iSourceIndex];
}

#endif // C_RING_BUFFER_H
