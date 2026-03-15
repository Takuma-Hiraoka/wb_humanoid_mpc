#pragma once

#include <robot_model/IDMapBase.h>
#include <robot_model/RobotDescription.h>

#include <functional>
#include <vector>

namespace robot::model {

template <typename T>
class JointIdMap : public IDMapBase<T> {
 public:
  explicit JointIdMap(const RobotDescription& robotDescription) : IDMapBase<T>(robotDescription.getNumJoints()) {}

  JointIdMap() = delete;

  //  Get a vector of joint properties given a vector of joint IDs
  template <typename Extractor>
  vector_t toVector(std::vector<joint_index_t> jointIds,
                    Extractor valueExtractor,
                    scalar_t defaultValue = std::numeric_limits<scalar_t>::quiet_NaN()) const {
    static_assert(
        std::is_invocable_r_v<scalar_t, Extractor, const T&>,
        "Extractor must return scalar_t");
    return this->toEigenVector(jointIds.begin(), jointIds.end(), valueExtractor, defaultValue);
  }

 private:
};

}  // namespace robot::model
