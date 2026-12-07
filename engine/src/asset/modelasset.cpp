#include "modelasset.h"

namespace mse
{
    uint64_t ModelAsset::GetByteSize() const
    {
        uint64_t bytes = Geometry.GetByteSize();
        for(const std::shared_ptr<const ImageData>& image : Images)
        {
            if(image != nullptr)
            {
                bytes += image->GetByteSize();
            }
        }
        return bytes;
    }
}
