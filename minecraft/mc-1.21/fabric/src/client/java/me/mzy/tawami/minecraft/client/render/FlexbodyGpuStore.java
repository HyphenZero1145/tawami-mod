package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.simulation.physics.FlexbodyContainer;

import java.util.Map;
import java.util.WeakHashMap;

/** Owns OpenGL skinning resources separately from simulation flexbody state. */
public final class FlexbodyGpuStore {
    private static final Map<FlexbodyContainer, ComputeSkinningPipeline> PIPELINES = new WeakHashMap<>();

    private FlexbodyGpuStore() {}

    /** Returns the render-thread pipeline associated with this flexbody, creating it if needed. */
    public static synchronized ComputeSkinningPipeline pipelineFor(FlexbodyContainer flex) {
        return PIPELINES.computeIfAbsent(flex, ignored -> new ComputeSkinningPipeline());
    }

    /** Releases the GPU resources for a vehicle being removed from the client world. */
    public static synchronized void release(FlexbodyContainer flex) {
        ComputeSkinningPipeline pipeline = PIPELINES.remove(flex);
        if (pipeline != null) {
            pipeline.free();
        }
    }
}
