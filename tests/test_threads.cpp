/**
 * Solves problems in several threads at once, each with its own Solver. Build it with ThreadSanitizer, which
 * reports what the threads share without a lock. See "Tests" in AGENTS.md.
 */
#include <atomic>
#include <cmath>
#include <iostream>
#include <thread>
#include <vector>

#include <marinholab/solvers/qpoases.h>

int main()
{
    std::atomic<int> failures{0};
    constexpr int THREADS = 4;
    std::vector<std::thread> threads;
    threads.reserve(THREADS);
    for (int t = 0; t < THREADS; ++t)
        threads.emplace_back([&failures, t]
        {
            const Eigen::MatrixXd H = Eigen::MatrixXd::Identity(2, 2);
            const Eigen::VectorXd f = Eigen::VectorXd::Constant(2, -1.0);
            Eigen::MatrixXd A(1, 2);
            A << 1.0, 0.0;
            for (int i = 0; i < 50; ++i)
            {
                marinholab::solvers::qpoases::Solver solver;
                // min 0.5*x'x - [1,1]'x  s.t. x0 <= limit  -> [limit, 1]
                const double limit = 0.1 * (t + 1);
                const Eigen::VectorXd x = solver.solve_quadratic_program(H, f, A, Eigen::VectorXd::Constant(1, limit),
                                                                        Eigen::MatrixXd::Zero(1, 2), Eigen::VectorXd::Zero(1));
                if (std::abs(x[0] - limit) > 1e-6 || std::abs(x[1] - 1.0) > 1e-6)
                    ++failures;

                // x0 <= -1 and x0 = 0 can't both hold. qpOASES reports it through its message handler
                bool rejected = false;
                try
                {
                    solver.solve_quadratic_program(H, f, A, Eigen::VectorXd::Constant(1, -1.0), A, Eigen::VectorXd::Zero(1));
                }
                catch (const std::exception&)
                {
                    rejected = true;
                }
                if (!rejected)
                    ++failures;
            }
        });
    for (auto& thread : threads)
        thread.join();
    std::cout << failures << " wrong answers\n";
    return failures == 0 ? 0 : 1;
}
