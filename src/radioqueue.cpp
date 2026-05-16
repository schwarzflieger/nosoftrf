#include "radioqueue.h"

bool RadioQueue::push(const RadioPacket& pkt)
{
    int next = (head + 1) % RADIO_QUEUE_SIZE;
    if(next == tail) return false; // full → drop

    buffer[head] = pkt;
    head = next;
    return true;
}

bool RadioQueue::pop(RadioPacket& pkt)
{
    if(head == tail) return false;

    pkt = buffer[tail];
    tail = (tail + 1) % RADIO_QUEUE_SIZE;
    return true;
}



