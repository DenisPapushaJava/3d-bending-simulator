#pragma once

#include "bending/application/BendRadiusBuilder.h"

namespace bending::cad {
class BendRadiusBuilder final : public application::BendRadiusBuilder {
  public:
    [[nodiscard]] application::BendRadiusResult
    build(application::DocumentPtr, const std::vector<std::optional<double>> &,
          application::FlatPatternRequest, std::stop_token,
          application::FlatPatternPtr preparedSource = {},
          bool allowCornerRelief = false) const override;
    [[nodiscard]] application::BendRadiusResult
    buildWithAxialRelief(application::DocumentPtr, const std::vector<std::optional<double>> &,
                         application::FlatPatternRequest,
                         const application::BendRadiusAxialRelief &, std::stop_token,
                         application::FlatPatternPtr = {}) const override;

  private:
    [[nodiscard]] application::BendRadiusResult
    buildVariant(application::DocumentPtr, const std::vector<std::optional<double>> &,
                 application::FlatPatternRequest, std::stop_token, application::FlatPatternPtr,
                 bool allowCornerRelief, const application::BendRadiusAxialRelief *) const;
};
} // namespace bending::cad
