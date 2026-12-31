#pragma once
#include "core.h"
#include <algorithm>
#include <exception>
#include <mutex>

namespace mg {
// Keep OpenMP in a regular function. MSVC /openmp cannot reliably resolve
// variables captured by a generic lambda in num_threads and if clauses.
inline void runPhotoStage(const Job &job, int count, const std::function<void(int)> &work,
                          const QString &label, int start, int span, bool concurrent = true) {
    const int threads = std::min(job.workers(), 8);
    std::atomic_bool failed{false};
    std::exception_ptr error;
    std::mutex progressMutex;
    int done = 0;
#pragma omp parallel for schedule(dynamic) num_threads(threads) if (concurrent)
    for (int i = 0; i < count; ++i) {
        if (failed.load())
            continue;
        try {
            work(i);
            std::lock_guard<std::mutex> lock(progressMutex);
            if (!failed.load()) {
                ++done;
                job.progress(start + span * done / count,
                             label + QString("  %1 / %2").arg(done).arg(count));
            }
        } catch (...) {
            // Only the first failing worker writes error. The implicit barrier
            // at the end of the loop precedes the rethrow on the calling thread.
            if (!failed.exchange(true))
                error = std::current_exception();
        }
    }
    if (error)
        std::rethrow_exception(error);
}
} // namespace mg
