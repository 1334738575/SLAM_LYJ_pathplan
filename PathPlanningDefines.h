#pragma once

#include <Eigen/Core>

#if defined(_WIN32) && defined(_MSC_VER)
#ifdef PATH_PLAN_LYJ_EXPORTS
#define PATH_PLAN_LYJ_API __declspec(dllexport)
#else
#define PATH_PLAN_LYJ_API __declspec(dllimport)
#endif
#else
#define PATH_PLAN_LYJ_API
#endif

namespace PATH_PLAN_LYJ
{
    enum PLANMETHOD
    {
        ASTAR = 0
    };

    typedef void *PathPlanHandle;

    struct PathPlanParam
    {
        /* data */
        PLANMETHOD method = ASTAR;
        std::string debugPath = "";
    };

}