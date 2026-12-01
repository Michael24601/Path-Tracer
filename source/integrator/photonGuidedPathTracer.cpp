
#include "integrator/photonGuidedPathTracer.hpp"
#include "bsdf/bsdfSample.hpp"
#include "core/instance.hpp"
#include "core/random.hpp"
#include "core/ray.hpp"
#include "core/scene.hpp"
#include "intersection/intersection.hpp"
#include "math/mathUtil.hpp"
#include "pathGuiding/kdTree.hpp"
#include "pathGuiding/quadTree.hpp"
#include "math/constants.hpp"
#include "sms/specularManifoldSampling.hpp"
#include "light/light.hpp"
#include "logger.hpp"
#include "bsdf/bsdf.hpp"
#include "bsdf/bsdfSample.hpp"
#include "photonMapping/photonMap.hpp"
#include "integrator/photonMappingIntegrator.hpp"
#include "renderer/progressReporter.hpp"
#include <utility>
#include "core/sceneUtil.hpp"
#include "logger.hpp"

#include "nextEventEstimation/nextEventEstimation.hpp"
#include "bsdf/bsdf.hpp"
#include <omp.h>


namespace pathtracer{


    PhotonGuidedPathTracer::PhotonGuidedPathTracer(int samples, 
        real alpha, int initialSamples, int iterations, 
        real c, int photonCount, real kernelRadius, 
        KernelType kernelType, int threshold, Scene& scene, 
        bool useHalfVector, bool biased, bool twoStage, int newtonIterations, 
        int unbiasedTrials, int biasedTrials, int maxDepth) :
        PixelIntegratorGuided(samples, alpha, initialSamples,
            iterations, c), m_photonCount{photonCount}, 
            m_kernelRadius{kernelRadius}, m_kernelType{kernelType},
            m_threshold{threshold}, m_maxDepth{maxDepth}{

        sms = new SpecularManifoldSampling(scene, useHalfVector, biased, 
            twoStage, newtonIterations, unbiasedTrials, biasedTrials);

        m_map = nullptr;
        
        assert(maxDepth > 0 && "Max depth must be positive");         
    }



    std::vector<std::vector<Vector3>> PhotonGuidedPathTracer::render(
        const Scene& scene, const Camera& camera, int width, int height, 
        ProgressReporter& reporter) {
        
        // First we trace photons
        if(m_map) delete m_map;
        m_map = tracePhotons(scene, reporter, m_photonCount, m_maxDepth, 
            m_threshold);

        LOG_INFO("Photon mapping was completed.");

        // Then we train, render, and return the result
        return PixelIntegratorGuided::render(scene, camera, width, height, reporter);
    }


    

    PhotonMap* PhotonGuidedPathTracer::tracePhotons(const Scene& scene,
        ProgressReporter& reporter, long long photonCount, int maxDepth,
        int threshold){

        // We create a photon vector for each thread to avoid data race
        std::vector<std::vector<Photon>> threadPhotons(omp_get_max_threads());

        // This is used for logging reports
        reporter.start(photonCount, "Photon Tracing");

        #pragma omp parallel
        {

            std::vector<Photon>& photons = threadPhotons[omp_get_thread_num()];

            // Here we disperse the photons
            #pragma omp for schedule(dynamic, 64)
            for (long long photonIndex = 0; photonIndex < photonCount; photonIndex++) {

                if(g_stopRendering){
                    continue;
                }

                const Light* light = UniformLight::sample(scene);
                EmissionSample sample = light->sampleEmission(scene);

                real lightPdf = UniformLight::pdf(scene, light);

                Vector3 intensity = sample.intensity / lightPdf;
                Vector3 throughput(1.0);

                Ray currRay(sample.point + sample.direction * SHADOW_EPSILON,
                    sample.direction);

                // We only care about the first two depths
                for (int depth = 0; depth < 2; depth++) {
                    
                    if (g_stopRendering) {
                        break;
                    }

                    Vector3 wo = -currRay.direction();

                    Intersection it = scene.intersect(currRay);

                    if (!it || it.instance()->emission()) {
                        break;
                    }

                    // We only store the photons if they hit a specular
                    // surface, then a non specular surface, which are
                    // paths that single scatter SMS can sample.
                    if (depth == 0 && !it.instance()->bsdf()->isSpecular()) {
                        break;
                    }
                    else if(depth == 1 && it.instance()->bsdf()->isSpecular()){
                        break;
                    }
                    else if(depth == 1){
                        Photon p{intensity, wo, it};
                        photons.push_back(p);
                    }

                    // Notice that when we sample the bsdf, we have to
                    // tell it we are doing photon mapping (adjoint = true),
                    // since it affects some bsdfs, like refractive specular
                    // lobes.
                    BsdfSample bsdfSample = it.sampleBsdf(wo, true);
                    Vector3 weight = bsdfSample.weight();

                    weight = weight * 
                        Util::shadingNormalAdjoint(bsdfSample.wi(), it, wo);
                        
                    throughput = throughput * weight;
                    intensity = intensity * weight;

                    currRay = Ray(it.position() + bsdfSample.wi() * SHADOW_EPSILON,
                        bsdfSample.wi());
                }

                // Everytime a path is done
                reporter.step();
            }
        }

        if (g_stopRendering){
            return nullptr;
        }

        // We then merge the photon vectors from each thread
        // (without copying).
        std::vector<Photon> photons;

        size_t totalCount = 0;
        for (const auto& localPhotons : threadPhotons) {
            totalCount += localPhotons.size();
        }

        photons.reserve(totalCount);

        for (auto& localPhotons : threadPhotons) {
            photons.insert(
                photons.end(),
                std::make_move_iterator(localPhotons.begin()),
                std::make_move_iterator(localPhotons.end())
            );
        }

        // Once we have our photons, we can create a map
        return new PhotonMap(std::move(photons), threshold);
    }


    Vector3 PhotonGuidedPathTracer::color(const Ray& ray, const Scene& scene) {

        Ray currRay = ray;
        Vector3 color = Vector3(0.0);
        Vector3 throughput = Vector3(1.0);

        // Alternate throughput for RR that uses bsdf pdf
        Vector3 rrWeight = Vector3(1.0);

        // Used for path guiding training
        std::vector<SurfacePoint> positions;
        std::vector<Vector3> weights;
        std::vector<Vector3> directions;
        std::vector<real> pdfs;
        std::vector<real> cosines;
        std::vector<Vector3> contributions;

        Vector3 finalEmission(0.0);

        // saves the last sms sample bounce index
        const Instance* lastInst = nullptr;


        // This includes the emission at every single point,
        // which is the same as 

        for(int i = 0; i < m_maxDepth; i++){

            Vector3 wo = -currRay.direction();

            // First we intersect the scene
            m_bounceCount++;
            Intersection it = scene.intersect(currRay);
            // If no hits (we can break or sample envmap)
            if(!it){
                break;
            }

            
            // If we have an emissive surface, add emission and break
            if(it.instance()->emission()){
                if (i == 0 || lastInst->bsdf()->isSpecular()){
                    Vector3 emission = it.evaluateEmission(wo);
                    color = color + emission * throughput;
                    finalEmission = emission;
                }
                
                break;
            }

            lastInst = it.instance();

            // ------ This next step is normal pathtracer ------

            // Russian roulette
            real p = Util::russianRoulette(rrWeight, i);
            if (Random::next() > p){
                break;
            }


            // ----------------------------- SMS -------------------------------

            Vector3 contribution(0.0);


            // Next even estimation
            if(!it.instance()->bsdf()->isSpecular()){

                NextEventSample s = NextEventEstimation::sample(scene, it);

                // Note that we evaluate, not sample the bsdf, since
                // we already have a wi, so we just need the value
                // and cosine. Also we ignore the pdf it returns since
                // this is the pdf of the bsdf having generated said
                // path (used in MIS for example).
                BsdfSample bsdfEval = it.evaluateBsdf(wo, s.sample.wi());

                if(!bsdfEval.isInvalid() && bsdfEval.cosine() > 0 && s.visibility) {

                    // However, when we train the full path later, the added
                    // contribution must also include the bsdf and cosine
                    contribution = contribution +
                        s.contribution * bsdfEval.bsdf() * bsdfEval.cosine();

                    // Contribution includes pdf
                    color = color + (contribution * throughput);

                }
            }


            // If the current surface is neither an emission nor specular,
            // we can try doing SMS.
            // We don't use guiding here, but we add the contributions
            // for the training down the line (NOT at this vertex).
            if(!it.instance()->bsdf()->isSpecular() && !it.instance()->emission() &&
                it.instance()->isCausticReceiver() && !m_trainTree && false){

                std::vector<SmsOutput> outputs = sms->sample(it, wo, &scene);

                // If it worked, we can just return contribution
                // weighted by throughput. Otherwise it is 0.0 anyway.
                
                for(const SmsOutput& output: outputs){

                    BsdfSample eval = it.evaluateBsdf(wo, output.wi);
                    Vector3 c = output.contribution * eval.bsdf() * eval.cosine();

                    contribution = contribution + c;
                }

                color = color + contribution * throughput;
            }

            bool flag = false;

            // We use the photon map during training instead
            if(!it.instance()->bsdf()->isSpecular() && m_trainTree){
                
                Vector3 irradiance(0.0);

                // We do density estimation here
                std::vector<Photon> photons;
                m_map->getPhotons(photons, it.position(), m_kernelRadius);
                real radiusSquared = m_kernelRadius * m_kernelRadius;

                for(Photon& photon: photons){
                    // We evaluate BSDF
                    // Recall that in photon mapping, the photons include the BSDF terms
                    // of all previous bounces, but not the current one
                    BsdfSample sample = it.evaluateBsdf(wo, photon.wi);

                    if(sample.isInvalid()){
                        continue;
                    }

                    // We ignore photons on opposite side
                    if(photon.point.geometryNormal().dot(it.geometryNormal()) < 0.0){
                        continue;
                    }

                    real distanceSquared = (photon.point.position() 
                        - it.position()).lengthSquared();

                    real kernelWeight = Kernel::weight(m_kernelType, distanceSquared, 
                            radiusSquared);

                    Vector3 intensity = photon.weight * sample.bsdf() 
                        * kernelWeight;
                        
                    // We can record the photon now
                    recordVertex(it, photon.wi, photon.weight * kernelWeight, 
                        scene);

                    // Note, we only use bsdf here, not the whole weight
                    irradiance = irradiance + intensity; 
                }

                // We only do density estimation when we have at
                // least pne photon (meaning a caustic). Otherwise
                // path continues.
                if(photons.size() > 0){
                    // Then we normalize the total to get the kernel,
                    // and we also use the photon count explicitely here.
                    irradiance = irradiance / (PI * radiusSquared * m_photonCount);
                    
                    // This is later normalized by number of photons
                    contribution = irradiance;

                    // No need to add the throughput since we use it for guiding,
                    // and the throughput is not part of the irradiance which
                    // is what's needed.
                    
                    flag = true;
                        
                }
            }


            // We add it here, be it 0.0 or whatever SMS contributed
            contributions.push_back(contribution);

            if(flag){
                break;
            }


            // If we have a non-null guide tree, we can use it to guide
            // samples.

            // ---------------------- PATH GUIDING ------------------------

            // This is sampled using the guided tree (if it exists),
            // with fallbacks to bsdf handled already.
            GuidedSample sample = sampleGuided(wo, it, scene);

            if(!sample.isValid){
                break;
            }

            if(sample.isGuided){
                // We need to compute the bsdf weight for the sake of RR
                Vector3 weight = it.evaluateBsdf(wo, sample.wi).weight();
                rrWeight = rrWeight * weight * (1.0f / p);
            }
            else{
                // If it is not guided, we just use it as is
                rrWeight = rrWeight * sample.weight * (1.0f / p);
            }

            // And we update the throughput (along with RR probability)
            sample.weight = sample.weight * (1.0f / p);

            // We then store, in a stack, the position, and the throughput
            // at this point.
            if(m_trainTree){
                weights.push_back(sample.weight);
                positions.push_back(it);
                directions.push_back(sample.wi);
                pdfs.push_back(sample.pdf);
                cosines.push_back(sample.cosine);
            }

            throughput = throughput * sample.weight;
            // The new ray starts at the last intersected point
            // and points towards the new intersected point.
            currRay = Ray(it.position() + sample.wi * SHADOW_EPSILON, sample.wi);

        }


        // Saved for training
        recordPath(positions, directions, weights, pdfs, cosines, 
            contributions, finalEmission, scene);

        return color;
    }


    void PhotonGuidedPathTracer::printStatistics(int width, int height) const {

        long long total = static_cast<long long>(width) * height * m_samples;
        real averageBounceCount = static_cast<real>(m_bounceCount) / total;

        LOG_DEBUG("Bounce count: " + std::to_string(m_bounceCount));
        LOG_DEBUG("Average bounce count: " + std::to_string(averageBounceCount));

        m_guideTree->printStatistics();
    }


}