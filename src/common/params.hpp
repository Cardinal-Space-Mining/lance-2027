// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Tunable values, described once, next to the code that uses them.
//
//   struct TrackerParams
//   {
//       double max_speed_mps{0.28};
//
//       void describe(ParamSet& set)
//       {
//           set.add("max_speed_mps", max_speed_mps, 0.05, 0.6,
//                   "Top speed along a path");
//       }
//   };
//
// From that come: the value's default, its limits, the page
// docs/reference/parameters.md, and the form in Orca. config/tuning/ holds only
// values that differ from the default.
//
// What belongs here: a number somebody will want to try another value of.
// Dimensions of the robot or the arena don't: they are in robot/. Anything that
// follows from other values doesn't either: compute it.

#pragma once

#include <map>
#include <string>
#include <variant>
#include <vector>


namespace lance
{

struct Param
{
    std::string name;  // with its unit: max_speed_mps
    std::variant<double*, int*, bool*, std::string*> value;
    double lowest{0.};
    double highest{0.};
    std::string help;

    std::string toText() const;
};

class ParamSet
{
public:
    void add(
        const std::string& name,
        double& value,
        double lowest,
        double highest,
        const std::string& help);
    void add(
        const std::string& name,
        int& value,
        int lowest,
        int highest,
        const std::string& help);
    void add(const std::string& name, bool& value, const std::string& help);
    void add(
        const std::string& name,
        std::string& value,
        const std::string& help);

public:
    /* Adds everything a struct describes under "group." */
    template<typename Params>
    void addGroup(const std::string& group, Params& params)
    {
        const std::string outer = this->prefix;
        this->prefix += group + ".";
        params.describe(*this);
        this->prefix = outer;
    }

public:
    /* Sets a value from text. Returns what is wrong with it, or "". Values
     * outside their limits are refused, not clamped: a typo should be seen. */
    std::string set(const std::string& name, const std::string& text);
    const std::vector<Param>& all() const { return this->params; }

protected:
    std::string prefix;
    std::vector<Param> params;
};

/* Reads a resolved file (launch/resolve.py writes them) for a program that
 * runs without ROS. Returns everything that is wrong, one line each. */
std::vector<std::string> loadParams(
    const std::string& file,
    const std::string& node,
    ParamSet& params);

}  // namespace lance
