#ifndef REX_TRACY_INTERNAL_HPP
#define REX_TRACY_INTERNAL_HPP

#include <mutex>

namespace tracy
{
class Worker;
}

namespace rex_tracy
{

// The held capture, shared by the capture calls and the queries. Read HeldWorker only under
// CaptureLock(): Discard frees the Worker under it.
std::mutex& CaptureLock();
tracy::Worker* HeldWorker();

}

#endif
