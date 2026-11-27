
#ifndef PATH_TRACER_PHOTON_GUIDED_PATH_TRACER_HPP
#define PATH_TRACER_PHOTON_GUIDED_PATH_TRACER_HPP

#include "pixelIntegratorGuided.hpp"
#include "photonMapping/kernel.hpp"
#include <cassert>
#include <atomic>

namespace pathtracer{

    class PhotonMap;
    class SpecularManifoldSampling;

    class PhotonGuidedPathTracer: public PixelIntegratorGuided {

    private:

        int m_maxDepth;

        KernelType m_kernelType;
        real m_kernelRadius;

        // Used to normalize irradiance
        int m_photonCount;

        // Threshold for photon kdTree
        int m_threshold;

        // Owns the photon map
        PhotonMap* m_map;

        SpecularManifoldSampling* sms;
        
        // Used for debugging
        std::atomic<long long> m_bounceCount{0};

    public:

        PhotonMap* tracePhotons(const Scene& scene, 
            ProgressReporter& reporter, long long photonCount, int maxDepth,
            int threshold);


        PhotonGuidedPathTracer(int samples, real alpha, int initialSamples, 
            int iterations, real c, int photonCount, real kernelRadius, 
            KernelType kernelType, int threshold, Scene& scene, 
            bool useHalfVector, bool biased, bool twoStage, int newtonIterations, 
            int unbiasedTrials, int biasedTrials, int maxDepth);


        // We will overwrite render() function in order to
        // include the photon mapping training phase.
        std::vector<std::vector<Vector3>> render(const Scene&, 
            const Camera&, int width, int height,
            ProgressReporter&) override;        
            

        Vector3 color(const Ray& ray, const Scene& scene) override;


        // The only statistic for a path tracer is the bounce count
        void printStatistics(int width, int height) const override;


        // Jittering used for anti-aliasing
        bool jitter() const override{
            return true;
        }


        std::string toString() const override{

            std::string ker;
            switch (m_kernelType){
                case KernelType::UNIFORM: ker = "UNIFORM"; break;
                case KernelType::EPANECHNIKOV: ker = "EPANECHNIKOV"; break;
                default: ker = " ";
            }

            return "PT PHOTON GUIDED ALPHA=" + std::to_string(m_alpha) 
                + " TRAINING_IT=" + std::to_string(m_iterations) 
                + " PHOTON_COUNT=" + std::to_string(m_photonCount)
                + " KERNEL=" + ker + " RADIUS=" + std::to_string(m_kernelRadius)
                + " SPP=" + std::to_string(m_samples);
        }


    };

}

#endif