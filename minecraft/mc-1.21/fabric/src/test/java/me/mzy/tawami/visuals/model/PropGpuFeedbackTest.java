package me.mzy.tawami.visuals.model;

import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import me.mzy.tawami.visuals.render.TransformFeedbackShaderLoader;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import org.lwjgl.glfw.GLFW;
import org.lwjgl.opengl.GL;
import org.lwjgl.opengl.GL11;
import org.lwjgl.opengl.GL13;
import org.lwjgl.opengl.GL15;
import org.lwjgl.opengl.GL20;
import org.lwjgl.opengl.GL30;
import org.lwjgl.opengl.GL31;
import org.lwjgl.system.MemoryUtil;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.FloatBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** Opt-in GPU acceptance for the actual transform-feedback shader, independent of Minecraft startup. */
public class PropGpuFeedbackTest {
    private static final String SHADER = "/assets/tawami/shaders/softbody_transform.vsh";

    /** Returns six floats per vertex: world position xyz followed by normalized normal xyz. */
    public static float[] reconstruct(FlexbodyContainer flex, float[] x, float[] y, float[] z, int count) {
        if (flex == null || x == null || y == null || z == null || count <= 0
                || count > flex.totalVertexCount) throw new IllegalArgumentException("Invalid GPU reconstruction inputs");
        try (FeedbackRunner runner = new FeedbackRunner()) {
            return runner.run(flex, x, y, z, count);
        }
    }

    @Test void hiddenOpenGl32CapturesKnownTranslatedAndRotatedTriangle() throws Exception {
        if (!Boolean.getBoolean("tawami.propGpu")) {
            Assumptions.abort("Opt-in GPU test: rerun with -Dtawami.propGpu=true");
        }
        try (FeedbackRunner runner = new FeedbackRunner()) {
            System.out.printf("GPU acceptance context: %s / %s / %s%n",
                    GL11.glGetString(GL11.GL_VENDOR), GL11.glGetString(GL11.GL_RENDERER), GL11.glGetString(GL11.GL_VERSION));
            FlexbodyContainer rig = triangleRig();
            // Triangle basis rotated +90 degrees around Z and translated to (2,3,4).
            float[] x = {2, 2, 1, 2};
            float[] y = {3, 4, 3, 3};
            float[] z = {4, 4, 4, 5};
            float[] result = runner.run(rig, x, y, z, 3);
            float[] expected = {2,3,4, 0,0,1, 2,4,4, 0,0,1, 1,3,4, 0,0,1};
            assertEquals(expected.length, result.length);
            for (int i = 0; i < expected.length; i++) assertEquals(expected[i], result[i], 2e-5f, "component " + i);
            assertEquals(GL11.GL_NO_ERROR, GL11.glGetError(), "OpenGL error after feedback readback");
        }
    }

    private static FlexbodyContainer triangleRig() {
        FlexbodyContainer f = new FlexbodyContainer();
        f.allocateSkinningBuffers(3);
        for (int i = 0; i < 3; i++) {
            f.vCenterNode[i] = 0; f.vVxNode[i] = 1; f.vVyNode[i] = 2; f.vVzNode[i] = -1;
            f.vUseCrossZ[i] = true;
            f.vRestCrossLength[i] = 1;
            f.vWeightZ[i] = 0;
            f.vNormWeightZ[i] = 1;
        }
        f.vWeightX[0]=0; f.vWeightY[0]=0;
        f.vWeightX[1]=1; f.vWeightY[1]=0;
        f.vWeightX[2]=0; f.vWeightY[2]=1;
        return f;
    }

    private static final class FeedbackRunner implements AutoCloseable {
        private long window;
        private int program;
        private int vao;
        private boolean glfwInitialized;
        private boolean capabilitiesCreated;
        private final List<Integer> buffers = new ArrayList<>();
        private final List<Integer> textures = new ArrayList<>();

        FeedbackRunner() {
            try {
                if (!GLFW.glfwInit()) throw new IllegalStateException("glfwInit returned false");
                glfwInitialized = true;
                GLFW.glfwDefaultWindowHints();
                GLFW.glfwWindowHint(GLFW.GLFW_VISIBLE, GLFW.GLFW_FALSE);
                GLFW.glfwWindowHint(GLFW.GLFW_CONTEXT_VERSION_MAJOR, 3);
                GLFW.glfwWindowHint(GLFW.GLFW_CONTEXT_VERSION_MINOR, 2);
                GLFW.glfwWindowHint(GLFW.GLFW_OPENGL_PROFILE, GLFW.GLFW_OPENGL_CORE_PROFILE);
                window = GLFW.glfwCreateWindow(16, 16, "Tawami GPU acceptance", 0, 0);
                if (window == 0) throw new IllegalStateException("glfwCreateWindow returned null");
                GLFW.glfwMakeContextCurrent(window);
                GL.createCapabilities();
                capabilitiesCreated = true;
                if (!GL.getCapabilities().OpenGL32) throw new IllegalStateException("OpenGL 3.2 unavailable");
                String source;
                try (InputStream in = PropGpuFeedbackTest.class.getResourceAsStream(SHADER)) {
                    if (in == null) throw new IllegalStateException("Missing shader resource " + SHADER);
                    source = new String(in.readAllBytes(), StandardCharsets.UTF_8);
                }
                program = TransformFeedbackShaderLoader.compile(source);
                vao = GL30.glGenVertexArrays();
            } catch (Throwable e) {
                close();
                throw new IllegalStateException("Hidden OpenGL acceptance context unavailable or shader setup failed", e);
            }
        }

        float[] run(FlexbodyContainer f, float[] x, float[] y, float[] z, int count) {
            if (count > f.totalVertexCount) throw new IllegalArgumentException("count exceeds rig vertices");
            int nodes = Math.min(Math.min(x.length, y.length), z.length);
            if (inferRequiredNodes(f, count) > nodes) throw new IllegalArgumentException("Rig references nodes beyond supplied positions");
            if (nodes <= 0) throw new IllegalArgumentException("No node positions supplied");
            int[] nodeRefs = nodeReferences(f, count);
            for (int n : nodeRefs) if (n >= nodes) throw new IllegalArgumentException("Rig references node " + n + " but only " + nodes + " positions supplied");

            ByteBuffer weights = MemoryUtil.memAlloc(count * 16), normals = MemoryUtil.memAlloc(count * 16);
            ByteBuffer offsets = MemoryUtil.memAlloc(count * 16), vz = MemoryUtil.memAlloc(count * 4);
            ByteBuffer nodeData = MemoryUtil.memAlloc(nodes * 16);
            ByteBuffer output = MemoryUtil.memAlloc(count * 24);
            try {
                for (int i=0;i<count;i++) {
                    boolean deform = f.vUseCrossZ[i] || f.vVzNode[i] >= 0;
                    weights.putFloat(f.vWeightX[i]).putFloat(f.vWeightY[i]).putFloat(f.vWeightZ[i]).putFloat(f.vCenterNode[i]);
                    normals.putFloat(f.vNormWeightX[i]).putFloat(f.vNormWeightY[i]).putFloat(f.vNormWeightZ[i]).putFloat(deform ? f.vVxNode[i] : -1);
                    offsets.putFloat(deform ? f.vRestCrossLength[i] : f.skinnedPosX[i]).putFloat(deform ? 0 : f.skinnedPosY[i]).putFloat(deform ? 0 : f.skinnedPosZ[i]).putFloat(deform ? f.vVyNode[i] : -1);
                    vz.putFloat(f.vVzNode[i]);
                }
                for (int i=0;i<nodes;i++) nodeData.putFloat(x[i]).putFloat(y[i]).putFloat(z[i]).putFloat(0);
                weights.flip(); normals.flip(); offsets.flip(); vz.flip(); nodeData.flip();
                int[] rigTex = {stream(weights, GL30.GL_RGBA32F), stream(normals, GL30.GL_RGBA32F), stream(offsets, GL30.GL_RGBA32F), stream(vz, GL30.GL_R32F)};
                int nodeTex = stream(nodeData, GL30.GL_RGBA32F);
                int out = GL15.glGenBuffers(); buffers.add(out);
                GL15.glBindBuffer(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, out);
                GL15.glBufferData(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, (long)count*24, GL15.GL_STREAM_READ);
                GL15.glBindBuffer(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, 0);
                int[] units = {0,1,2,3,4};
                int[] tex = {rigTex[0],rigTex[1],rigTex[2],rigTex[3],nodeTex};
                GL20.glUseProgram(program);
                String[] uniforms = {"uRigWeights","uRigNormals","uRigOffsets","uRigVz","uPhysicsNodes"};
                for(int i=0;i<units.length;i++) {
                    int loc=GL20.glGetUniformLocation(program, uniforms[i]);
                    if(loc<0) throw new IllegalStateException("Missing shader uniform " + uniforms[i]);
                    GL20.glUniform1i(loc, units[i]); GL13.glActiveTexture(GL13.GL_TEXTURE0+units[i]); GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER,tex[i]);
                }
                GL30.glBindVertexArray(vao);
                GL30.glBindBufferBase(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,0,out);
                GL11.glEnable(GL30.GL_RASTERIZER_DISCARD);
                GL30.glBeginTransformFeedback(GL11.GL_POINTS);
                GL11.glDrawArrays(GL11.GL_POINTS,0,count);
                GL30.glEndTransformFeedback();
                GL11.glDisable(GL30.GL_RASTERIZER_DISCARD);
                GL15.glBindBuffer(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,out);
                output.clear();
                GL15.glGetBufferSubData(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,0,output);
                output.position(0).limit(count * 24);
                if (GL11.glGetError()!=GL11.GL_NO_ERROR) throw new IllegalStateException("OpenGL error in transform feedback");
                FloatBuffer floats=output.asFloatBuffer(); float[] result=new float[count*6]; floats.get(result); return result;
            } finally {
                MemoryUtil.memFree(weights); MemoryUtil.memFree(normals); MemoryUtil.memFree(offsets); MemoryUtil.memFree(vz); MemoryUtil.memFree(nodeData); MemoryUtil.memFree(output);
                for (int i=0;i<5;i++) { GL13.glActiveTexture(GL13.GL_TEXTURE0+i); GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER,0); }
                GL13.glActiveTexture(GL13.GL_TEXTURE0); GL30.glBindVertexArray(0); GL30.glBindBufferBase(GL30.GL_TRANSFORM_FEEDBACK_BUFFER,0,0); GL20.glUseProgram(0);
            }
        }

        private static int inferRequiredNodes(FlexbodyContainer f,int count) { int max=0; int[] refs=nodeReferences(f,count); for(int v:refs) max=Math.max(max,v+1); return max; }
        private static int[] nodeReferences(FlexbodyContainer f,int count) { int[] a=new int[count*4]; for(int i=0;i<count;i++){a[i*4]=f.vCenterNode[i];a[i*4+1]=f.vVxNode[i];a[i*4+2]=f.vVyNode[i];a[i*4+3]=f.vVzNode[i];} return a; }
        private int stream(ByteBuffer data,int format) {
            int buffer=GL15.glGenBuffers(); buffers.add(buffer); GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER,buffer); GL15.glBufferData(GL31.GL_TEXTURE_BUFFER,data,GL15.GL_STATIC_DRAW);
            int texture=GL11.glGenTextures(); textures.add(texture); GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER,texture); GL31.glTexBuffer(GL31.GL_TEXTURE_BUFFER,format,buffer); return texture;
        }
        public void close() {
            if(window!=0) { GLFW.glfwMakeContextCurrent(window); if(capabilitiesCreated) {
                for(int t:textures) GL11.glDeleteTextures(t); for(int b:buffers) GL15.glDeleteBuffers(b);
                if(vao!=0) GL30.glDeleteVertexArrays(vao); if(program!=0) GL20.glDeleteProgram(program);
                GL.setCapabilities(null);
                capabilitiesCreated=false;
            } GLFW.glfwDestroyWindow(window); window=0; }
            if(glfwInitialized) { GLFW.glfwTerminate(); glfwInitialized=false; }
        }
    }
}
