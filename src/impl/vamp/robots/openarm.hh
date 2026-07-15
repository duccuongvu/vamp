#pragma once

#include <vamp/vector.hh>
#include <vamp/vector/math.hh>
#include <vamp/collision/environment.hh>
#include <vamp/collision/validity.hh>

// NOLINTBEGIN(*-magic-numbers)
namespace vamp::robots
{
struct Openarm
{
    static constexpr char* name = "openarm";
    static constexpr std::size_t dimension = 7;
    static constexpr std::size_t n_spheres = 39;
    static constexpr float min_radius = 0.009999999776482582;
    static constexpr float max_radius = 0.10000000149011612;
    static constexpr std::size_t resolution = 32;

    static constexpr std::array<std::string_view, dimension> joint_names = {"openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3", "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6", "openarm_left_joint7"};
    static constexpr char* end_effector = "openarm_left_ee_base_link";

    using Configuration = FloatVector<dimension>;
    using ConfigurationArray = std::array<FloatT, dimension>;

    struct alignas(FloatVectorAlignment) ConfigurationBuffer
        : std::array<float, Configuration::num_scalars_rounded>
    {
    };

    template <std::size_t rake>
    using ConfigurationBlock = FloatVector<rake, dimension>;

    template <std::size_t rake>
    struct Spheres
    {
        FloatVector<rake, n_spheres> x;
        FloatVector<rake, n_spheres> y;
        FloatVector<rake, n_spheres> z;
        FloatVector<rake, n_spheres> r;
    };

    alignas(Configuration::S::Alignment) static constexpr std::array<float, dimension> s_m{
        4.88700008392334, 3.4906299114227295, 3.1415998935699463, 2.44350004196167, 3.1415998935699463, 1.5707999467849731, 3.1415998935699463
    };

    alignas(Configuration::S::Alignment) static constexpr std::array<float, dimension> s_a{
        -3.4907000064849854, -3.3160998821258545, -1.5707999467849731, 0.0, -1.5707999467849731, -0.7853999733924866, -1.5707999467849731
    };

    alignas(Configuration::S::Alignment) static constexpr std::array<float, dimension> d_m{
        0.20462451875209808, 0.28648123145103455, 0.31830912828445435, 0.40924903750419617, 0.31830912828445435, 0.6366182565689087, 0.31830912828445435
    };

    static inline void scale_configuration(Configuration& q) noexcept
    {
        q = q * Configuration(s_m) + Configuration(s_a);
    }

    static inline void descale_configuration(Configuration& q) noexcept
    {
        q = (q - Configuration(s_a)) * Configuration(d_m);
    }

    template <std::size_t rake>
    static inline void scale_configuration_block(ConfigurationBlock<rake> &q) noexcept
    {
        q[0] = -3.4907000064849854 + (q[0] * 4.88700008392334);
q[1] = -3.3160998821258545 + (q[1] * 3.4906299114227295);
q[2] = -1.5707999467849731 + (q[2] * 3.1415998935699463);
q[3] = 0.0 + (q[3] * 2.44350004196167);
q[4] = -1.5707999467849731 + (q[4] * 3.1415998935699463);
q[5] = -0.7853999733924866 + (q[5] * 1.5707999467849731);
q[6] = -1.5707999467849731 + (q[6] * 3.1415998935699463);

    }

    template <std::size_t rake>
    static inline void descale_configuration_block(ConfigurationBlock<rake> & q) noexcept
    {
        q[0] = 0.20462451875209808 * (q[0] - -3.4907000064849854);
q[1] = 0.28648123145103455 * (q[1] - -3.3160998821258545);
q[2] = 0.31830912828445435 * (q[2] - -1.5707999467849731);
q[3] = 0.40924903750419617 * (q[3] - 0.0);
q[4] = 0.31830912828445435 * (q[4] - -1.5707999467849731);
q[5] = 0.6366182565689087 * (q[5] - -0.7853999733924866);
q[6] = 0.31830912828445435 * (q[6] - -1.5707999467849731);

    }

    inline static auto space_measure() noexcept -> float
    {
        return 2030.1683675278796;
    }

    template <std::size_t rake>
    static inline void sphere_fk(const ConfigurationBlock<rake> &x, Spheres<rake> &out) noexcept
    {
        std::array<FloatVector<rake, 1>, 26> v;
        std::array<FloatVector<rake, 1>, 156> y;

           v[0] = sin(x[0]);
   v[1] = cos(x[1]);
   v[2] = v[0] * v[1];
   v[3] = cos(x[2]);
   v[4] = -1. * -1. * (1. - v[3]) + v[3];
   v[5] = v[2] * v[4];
   y[64] = -0.0662500000000008 * v[2];
   y[52] = -0.05 * v[5] + y[64];
   v[2] = -1. * sin(x[1]);
   v[6] = 0. - v[2];
   v[7] = v[6] * v[4];
   y[65] = 0.1535 + -0.0662500000000008 * v[6];
   y[53] = -0.05 * v[7] + y[65];
   v[6] = cos(x[0]);
   v[8] = v[6] * v[1];
   v[4] = v[8] * v[4];
   y[66] = 0.698 + -0.0662500000000008 * v[8];
   y[54] = -0.05 * v[4] + y[66];
   y[56] = -0.1 * v[5] + y[64];
   y[57] = -0.1 * v[7] + y[65];
   y[58] = -0.1 * v[4] + y[66];
   y[60] = -0.15 * v[5] + y[64];
   y[61] = -0.15 * v[7] + y[65];
   y[62] = -0.15 * v[4] + y[66];
   v[8] = -1. * -1. * (1. - v[1]) + v[1];
   v[9] = v[6] * v[8];
   v[10] = v[0] * v[2];
   v[11] = -1. * sin(x[2]);
   v[12] = v[9] * v[3] + v[10] * v[11];
   v[13] = -1. * sin(x[3]);
   v[14] = cos(x[3]);
   v[15] = v[12] * v[13] + v[5] * v[14];
   v[16] = y[64] + -0.15375 * v[5];
   y[68] = -0.1 * v[15] + v[16];
   v[17] = v[1] * v[11];
   v[18] = v[17] * v[13] + v[7] * v[14];
   v[19] = y[65] + -0.15375 * v[7];
   y[69] = -0.1 * v[18] + v[19];
   v[8] = (- v[0]) * v[8];
   v[6] = v[6] * v[2];
   v[2] = v[8] * v[3] + v[6] * v[11];
   v[0] = v[2] * v[13] + v[4] * v[14];
   v[20] = y[66] + -0.15375 * v[4];
   y[70] = -0.1 * v[0] + v[20];
   y[72] = -0.05 * v[15] + v[16];
   y[73] = -0.05 * v[18] + v[19];
   y[74] = -0.05 * v[0] + v[20];
   y[76] = v[16] + -0.0955000000000005 * v[15];
   y[77] = v[19] + -0.0955000000000005 * v[18];
   y[78] = v[20] + -0.0955000000000005 * v[0];
   v[20] = cos(x[4]);
   v[19] = -1. * -1. * (1. - v[20]) + v[20];
   v[15] = v[15] * v[19];
   y[80] = -0.05 * v[15] + y[76];
   v[18] = v[18] * v[19];
   y[81] = -0.05 * v[18] + y[77];
   v[19] = v[0] * v[19];
   y[82] = -0.05 * v[19] + y[78];
   y[84] = y[76] + -0.120499999999998 * v[15];
   y[85] = y[77] + -0.120499999999998 * v[18];
   y[86] = y[78] + -0.120499999999998 * v[19];
   v[13] = 0. - v[13];
   v[12] = v[12] * v[14] + v[5] * v[13];
   v[11] = 0. - v[11];
   v[5] = -1. * -1. * (1. - v[14]) + v[14];
   v[10] = (v[9] * v[11] + v[10] * v[3]) * v[5];
   v[9] = -1. * sin(x[4]);
   v[0] = sin(x[6]);
   v[16] = 0. - v[9];
   v[21] = v[12] * v[16] + v[10] * v[20];
   v[22] = sin(x[5]);
   v[23] = - v[22];
   v[24] = cos(x[5]);
   v[25] = cos(x[6]);
   v[10] = (v[12] * v[20] + v[10] * v[9]) * v[0] + (v[21] * v[23] + v[15] * v[24]) * v[25];
   y[88] = -0.08 * v[10] + y[84];
   v[17] = v[17] * v[14] + v[7] * v[13];
   v[1] = v[1] * v[3] * v[5];
   v[7] = v[17] * v[16] + v[1] * v[20];
   v[1] = (v[17] * v[20] + v[1] * v[9]) * v[0] + (v[7] * v[23] + v[18] * v[24]) * v[25];
   y[89] = -0.08 * v[1] + y[85];
   v[13] = v[2] * v[14] + v[4] * v[13];
   v[5] = (v[8] * v[11] + v[6] * v[3]) * v[5];
   v[16] = v[13] * v[16] + v[5] * v[20];
   v[5] = (v[13] * v[20] + v[5] * v[9]) * v[0] + (v[16] * v[23] + v[19] * v[24]) * v[25];
   y[90] = -0.08 * v[5] + y[86];
   y[92] = -0.18 * v[10] + y[84];
   y[93] = -0.18 * v[1] + y[85];
   y[94] = -0.18 * v[5] + y[86];
   y[96] = -0.12 * v[10] + y[84];
   y[97] = -0.12 * v[1] + y[85];
   y[98] = -0.12 * v[5] + y[86];
   v[21] = v[21] * v[24] + v[15] * v[22];
   y[100] = 0.01 * v[21] + -0.12 * v[10] + y[84];
   v[7] = v[7] * v[24] + v[18] * v[22];
   y[101] = 0.01 * v[7] + -0.12 * v[1] + y[85];
   v[16] = v[16] * v[24] + v[19] * v[22];
   y[102] = 0.01 * v[16] + -0.12 * v[5] + y[86];
   y[104] = 0.02 * v[21] + -0.12 * v[10] + y[84];
   y[105] = 0.02 * v[7] + -0.12 * v[1] + y[85];
   y[106] = 0.02 * v[16] + -0.12 * v[5] + y[86];
   y[108] = 0.03 * v[21] + -0.12 * v[10] + y[84];
   y[109] = 0.03 * v[7] + -0.12 * v[1] + y[85];
   y[110] = 0.03 * v[16] + -0.12 * v[5] + y[86];
   y[112] = 0.04 * v[21] + -0.12 * v[10] + y[84];
   y[113] = 0.04 * v[7] + -0.12 * v[1] + y[85];
   y[114] = 0.04 * v[16] + -0.12 * v[5] + y[86];
   y[116] = 0.05 * v[21] + -0.12 * v[10] + y[84];
   y[117] = 0.05 * v[7] + -0.12 * v[1] + y[85];
   y[118] = 0.05 * v[16] + -0.12 * v[5] + y[86];
   y[120] = 0.06 * v[21] + -0.12 * v[10] + y[84];
   y[121] = 0.06 * v[7] + -0.12 * v[1] + y[85];
   y[122] = 0.06 * v[16] + -0.12 * v[5] + y[86];
   y[124] = 0.07 * v[21] + -0.12 * v[10] + y[84];
   y[125] = 0.07 * v[7] + -0.12 * v[1] + y[85];
   y[126] = 0.07 * v[16] + -0.12 * v[5] + y[86];
   y[128] = -0.01 * v[21] + -0.12 * v[10] + y[84];
   y[129] = -0.01 * v[7] + -0.12 * v[1] + y[85];
   y[130] = -0.01 * v[16] + -0.12 * v[5] + y[86];
   y[132] = -0.02 * v[21] + -0.12 * v[10] + y[84];
   y[133] = -0.02 * v[7] + -0.12 * v[1] + y[85];
   y[134] = -0.02 * v[16] + -0.12 * v[5] + y[86];
   y[136] = -0.03 * v[21] + -0.12 * v[10] + y[84];
   y[137] = -0.03 * v[7] + -0.12 * v[1] + y[85];
   y[138] = -0.03 * v[16] + -0.12 * v[5] + y[86];
   y[140] = -0.04 * v[21] + -0.12 * v[10] + y[84];
   y[141] = -0.04 * v[7] + -0.12 * v[1] + y[85];
   y[142] = -0.04 * v[16] + -0.12 * v[5] + y[86];
   y[144] = -0.05 * v[21] + -0.12 * v[10] + y[84];
   y[145] = -0.05 * v[7] + -0.12 * v[1] + y[85];
   y[146] = -0.05 * v[16] + -0.12 * v[5] + y[86];
   y[148] = -0.06 * v[21] + -0.12 * v[10] + y[84];
   y[149] = -0.06 * v[7] + -0.12 * v[1] + y[85];
   y[150] = -0.06 * v[16] + -0.12 * v[5] + y[86];
   y[152] = -0.07 * v[21] + -0.12 * v[10] + y[84];
   y[153] = -0.07 * v[7] + -0.12 * v[1] + y[85];
   y[154] = -0.07 * v[16] + -0.12 * v[5] + y[86];
   // dependent variables without operations
   y[0] = 0.;
   y[1] = 0.;
   y[2] = 0.1;
   y[3] = 0.0500000007450581;
   y[4] = 0.;
   y[5] = 0.;
   y[6] = 0.15;
   y[7] = 0.0500000007450581;
   y[8] = 0.;
   y[9] = 0.;
   y[10] = 0.2;
   y[11] = 0.0500000007450581;
   y[12] = 0.;
   y[13] = 0.;
   y[14] = 0.25;
   y[15] = 0.0500000007450581;
   y[16] = 0.;
   y[17] = 0.;
   y[18] = 0.3;
   y[19] = 0.0500000007450581;
   y[20] = 0.;
   y[21] = 0.;
   y[22] = 0.35;
   y[23] = 0.0500000007450581;
   y[24] = 0.;
   y[25] = 0.;
   y[26] = 0.4;
   y[27] = 0.0500000007450581;
   y[28] = 0.;
   y[29] = 0.;
   y[30] = 0.45;
   y[31] = 0.0500000007450581;
   y[32] = 0.;
   y[33] = 0.;
   y[34] = 0.5;
   y[35] = 0.0500000007450581;
   y[36] = 0.;
   y[37] = 0.;
   y[38] = 0.55;
   y[39] = 0.0500000007450581;
   y[40] = 0.;
   y[41] = 0.;
   y[42] = 0.6;
   y[43] = 0.0500000007450581;
   y[44] = 0.;
   y[45] = 0.;
   y[46] = 0.68;
   y[47] = 0.100000001490116;
   y[48] = 0.;
   y[49] = 0.1535;
   y[50] = 0.698;
   y[51] = 0.0500000007450581;
   y[55] = 0.0399999991059303;
   y[59] = 0.0350000001490116;
   y[63] = 0.0350000001490116;
   y[67] = 0.0350000001490116;
   y[71] = 0.0350000001490116;
   y[75] = 0.0350000001490116;
   y[79] = 0.0399999991059303;
   y[83] = 0.0399999991059303;
   y[87] = 0.0399999991059303;
   y[91] = 0.0399999991059303;
   y[95] = 0.0399999991059303;
   y[99] = 0.00999999977648258;
   y[103] = 0.00999999977648258;
   y[107] = 0.00999999977648258;
   y[111] = 0.00999999977648258;
   y[115] = 0.00999999977648258;
   y[119] = 0.00999999977648258;
   y[123] = 0.00999999977648258;
   y[127] = 0.00999999977648258;
   y[131] = 0.00999999977648258;
   y[135] = 0.00999999977648258;
   y[139] = 0.00999999977648258;
   y[143] = 0.00999999977648258;
   y[147] = 0.00999999977648258;
   y[151] = 0.00999999977648258;
   y[155] = 0.00999999977648258;


        for (auto i = 0U; i < 39; ++i)
        {
            out.x[i] = y[i * 4 + 0];
            out.y[i] = y[i * 4 + 1];
            out.z[i] = y[i * 4 + 2];
            out.r[i] = y[i * 4 + 3];
        }
    }

    using Debug = std::pair<std::vector<std::vector<std::string>>, std::vector<std::pair<std::size_t, std::size_t>>>;

    template <std::size_t rake>
        static inline auto fkcc_debug(
            const vamp::collision::Environment<FloatVector<rake>> &environment,
            const ConfigurationBlock<rake> &x) noexcept -> Debug
    {
        std::array<FloatVector<rake, 1>, 33> v;
        std::array<FloatVector<rake, 1>, 184> y;

           v[0] = sin(x[0]);
   v[1] = cos(x[1]);
   v[2] = v[0] * v[1];
   v[3] = cos(x[2]);
   v[4] = -1. * -1. * (1. - v[3]) + v[3];
   v[5] = v[2] * v[4];
   y[64] = -0.0662500000000008 * v[2];
   y[52] = -0.05 * v[5] + y[64];
   v[2] = -1. * sin(x[1]);
   v[6] = 0. - v[2];
   v[7] = v[6] * v[4];
   y[65] = 0.1535 + -0.0662500000000008 * v[6];
   y[53] = -0.05 * v[7] + y[65];
   v[6] = cos(x[0]);
   v[8] = v[6] * v[1];
   v[4] = v[8] * v[4];
   y[66] = 0.698 + -0.0662500000000008 * v[8];
   y[54] = -0.05 * v[4] + y[66];
   y[56] = -0.1 * v[5] + y[64];
   y[57] = -0.1 * v[7] + y[65];
   y[58] = -0.1 * v[4] + y[66];
   y[60] = -0.15 * v[5] + y[64];
   y[61] = -0.15 * v[7] + y[65];
   y[62] = -0.15 * v[4] + y[66];
   v[8] = -1. * -1. * (1. - v[1]) + v[1];
   v[9] = v[6] * v[8];
   v[10] = v[0] * v[2];
   v[11] = -1. * sin(x[2]);
   v[12] = v[9] * v[3] + v[10] * v[11];
   v[13] = -1. * sin(x[3]);
   v[14] = cos(x[3]);
   v[15] = v[12] * v[13] + v[5] * v[14];
   v[16] = y[64] + -0.15375 * v[5];
   y[68] = -0.1 * v[15] + v[16];
   v[17] = v[1] * v[11];
   v[18] = v[17] * v[13] + v[7] * v[14];
   v[19] = y[65] + -0.15375 * v[7];
   y[69] = -0.1 * v[18] + v[19];
   v[8] = (- v[0]) * v[8];
   v[6] = v[6] * v[2];
   v[2] = v[8] * v[3] + v[6] * v[11];
   v[0] = v[2] * v[13] + v[4] * v[14];
   v[20] = y[66] + -0.15375 * v[4];
   y[70] = -0.1 * v[0] + v[20];
   y[72] = -0.05 * v[15] + v[16];
   y[73] = -0.05 * v[18] + v[19];
   y[74] = -0.05 * v[0] + v[20];
   y[76] = v[16] + -0.0955000000000005 * v[15];
   y[77] = v[19] + -0.0955000000000005 * v[18];
   y[78] = v[20] + -0.0955000000000005 * v[0];
   v[21] = cos(x[4]);
   v[22] = -1. * -1. * (1. - v[21]) + v[21];
   v[23] = v[15] * v[22];
   y[80] = -0.05 * v[23] + y[76];
   v[24] = v[18] * v[22];
   y[81] = -0.05 * v[24] + y[77];
   v[22] = v[0] * v[22];
   y[82] = -0.05 * v[22] + y[78];
   y[84] = y[76] + -0.120499999999998 * v[23];
   y[85] = y[77] + -0.120499999999998 * v[24];
   y[86] = y[78] + -0.120499999999998 * v[22];
   v[13] = 0. - v[13];
   v[12] = v[12] * v[14] + v[5] * v[13];
   v[11] = 0. - v[11];
   v[25] = -1. * -1. * (1. - v[14]) + v[14];
   v[10] = (v[9] * v[11] + v[10] * v[3]) * v[25];
   v[9] = -1. * sin(x[4]);
   v[26] = sin(x[6]);
   v[27] = 0. - v[9];
   v[28] = v[12] * v[27] + v[10] * v[21];
   v[29] = sin(x[5]);
   v[30] = - v[29];
   v[31] = cos(x[5]);
   v[32] = cos(x[6]);
   v[10] = (v[12] * v[21] + v[10] * v[9]) * v[26] + (v[28] * v[30] + v[23] * v[31]) * v[32];
   y[88] = -0.08 * v[10] + y[84];
   v[17] = v[17] * v[14] + v[7] * v[13];
   v[1] = v[1] * v[3] * v[25];
   v[12] = v[17] * v[27] + v[1] * v[21];
   v[1] = (v[17] * v[21] + v[1] * v[9]) * v[26] + (v[12] * v[30] + v[24] * v[31]) * v[32];
   y[89] = -0.08 * v[1] + y[85];
   v[13] = v[2] * v[14] + v[4] * v[13];
   v[25] = (v[8] * v[11] + v[6] * v[3]) * v[25];
   v[27] = v[13] * v[27] + v[25] * v[21];
   v[25] = (v[13] * v[21] + v[25] * v[9]) * v[26] + (v[27] * v[30] + v[22] * v[31]) * v[32];
   y[90] = -0.08 * v[25] + y[86];
   y[92] = -0.18 * v[10] + y[84];
   y[93] = -0.18 * v[1] + y[85];
   y[94] = -0.18 * v[25] + y[86];
   y[96] = -0.12 * v[10] + y[84];
   y[97] = -0.12 * v[1] + y[85];
   y[98] = -0.12 * v[25] + y[86];
   v[28] = v[28] * v[31] + v[23] * v[29];
   y[100] = 0.01 * v[28] + -0.12 * v[10] + y[84];
   v[12] = v[12] * v[31] + v[24] * v[29];
   y[101] = 0.01 * v[12] + -0.12 * v[1] + y[85];
   v[27] = v[27] * v[31] + v[22] * v[29];
   y[102] = 0.01 * v[27] + -0.12 * v[25] + y[86];
   y[104] = 0.02 * v[28] + -0.12 * v[10] + y[84];
   y[105] = 0.02 * v[12] + -0.12 * v[1] + y[85];
   y[106] = 0.02 * v[27] + -0.12 * v[25] + y[86];
   y[108] = 0.03 * v[28] + -0.12 * v[10] + y[84];
   y[109] = 0.03 * v[12] + -0.12 * v[1] + y[85];
   y[110] = 0.03 * v[27] + -0.12 * v[25] + y[86];
   y[112] = 0.04 * v[28] + -0.12 * v[10] + y[84];
   y[113] = 0.04 * v[12] + -0.12 * v[1] + y[85];
   y[114] = 0.04 * v[27] + -0.12 * v[25] + y[86];
   y[116] = 0.05 * v[28] + -0.12 * v[10] + y[84];
   y[117] = 0.05 * v[12] + -0.12 * v[1] + y[85];
   y[118] = 0.05 * v[27] + -0.12 * v[25] + y[86];
   y[120] = 0.06 * v[28] + -0.12 * v[10] + y[84];
   y[121] = 0.06 * v[12] + -0.12 * v[1] + y[85];
   y[122] = 0.06 * v[27] + -0.12 * v[25] + y[86];
   y[124] = 0.07 * v[28] + -0.12 * v[10] + y[84];
   y[125] = 0.07 * v[12] + -0.12 * v[1] + y[85];
   y[126] = 0.07 * v[27] + -0.12 * v[25] + y[86];
   y[128] = -0.01 * v[28] + -0.12 * v[10] + y[84];
   y[129] = -0.01 * v[12] + -0.12 * v[1] + y[85];
   y[130] = -0.01 * v[27] + -0.12 * v[25] + y[86];
   y[132] = -0.02 * v[28] + -0.12 * v[10] + y[84];
   y[133] = -0.02 * v[12] + -0.12 * v[1] + y[85];
   y[134] = -0.02 * v[27] + -0.12 * v[25] + y[86];
   y[136] = -0.03 * v[28] + -0.12 * v[10] + y[84];
   y[137] = -0.03 * v[12] + -0.12 * v[1] + y[85];
   y[138] = -0.03 * v[27] + -0.12 * v[25] + y[86];
   y[140] = -0.04 * v[28] + -0.12 * v[10] + y[84];
   y[141] = -0.04 * v[12] + -0.12 * v[1] + y[85];
   y[142] = -0.04 * v[27] + -0.12 * v[25] + y[86];
   y[144] = -0.05 * v[28] + -0.12 * v[10] + y[84];
   y[145] = -0.05 * v[12] + -0.12 * v[1] + y[85];
   y[146] = -0.05 * v[27] + -0.12 * v[25] + y[86];
   y[148] = -0.06 * v[28] + -0.12 * v[10] + y[84];
   y[149] = -0.06 * v[12] + -0.12 * v[1] + y[85];
   y[150] = -0.06 * v[27] + -0.12 * v[25] + y[86];
   y[152] = -0.07 * v[28] + -0.12 * v[10] + y[84];
   y[153] = -0.07 * v[12] + -0.12 * v[1] + y[85];
   y[154] = -0.07 * v[27] + -0.12 * v[25] + y[86];
   y[164] = -0.0750000029802322 * v[5] + y[64];
   y[165] = -0.0750000029802322 * v[7] + y[65];
   y[166] = -0.0750000029802322 * v[4] + y[66];
   y[168] = -0.0750000029802322 * v[15] + v[16];
   y[169] = -0.0750000029802322 * v[18] + v[19];
   y[170] = -0.0750000029802322 * v[0] + v[20];
   y[172] = -0.025000000372529 * v[23] + y[76];
   y[173] = -0.025000000372529 * v[24] + y[77];
   y[174] = -0.025000000372529 * v[22] + y[78];
   y[180] = -0.129999995231628 * v[10] + y[84];
   y[181] = -0.129999995231628 * v[1] + y[85];
   y[182] = -0.129999995231628 * v[25] + y[86];
   // variable duplicates: 3
   y[176] = y[84];
   y[177] = y[85];
   y[178] = y[86];
   // dependent variables without operations
   y[0] = 0.;
   y[1] = 0.;
   y[2] = 0.1;
   y[3] = 0.0500000007450581;
   y[4] = 0.;
   y[5] = 0.;
   y[6] = 0.15;
   y[7] = 0.0500000007450581;
   y[8] = 0.;
   y[9] = 0.;
   y[10] = 0.2;
   y[11] = 0.0500000007450581;
   y[12] = 0.;
   y[13] = 0.;
   y[14] = 0.25;
   y[15] = 0.0500000007450581;
   y[16] = 0.;
   y[17] = 0.;
   y[18] = 0.3;
   y[19] = 0.0500000007450581;
   y[20] = 0.;
   y[21] = 0.;
   y[22] = 0.35;
   y[23] = 0.0500000007450581;
   y[24] = 0.;
   y[25] = 0.;
   y[26] = 0.4;
   y[27] = 0.0500000007450581;
   y[28] = 0.;
   y[29] = 0.;
   y[30] = 0.45;
   y[31] = 0.0500000007450581;
   y[32] = 0.;
   y[33] = 0.;
   y[34] = 0.5;
   y[35] = 0.0500000007450581;
   y[36] = 0.;
   y[37] = 0.;
   y[38] = 0.55;
   y[39] = 0.0500000007450581;
   y[40] = 0.;
   y[41] = 0.;
   y[42] = 0.6;
   y[43] = 0.0500000007450581;
   y[44] = 0.;
   y[45] = 0.;
   y[46] = 0.68;
   y[47] = 0.100000001490116;
   y[48] = 0.;
   y[49] = 0.1535;
   y[50] = 0.698;
   y[51] = 0.0500000007450581;
   y[55] = 0.0399999991059303;
   y[59] = 0.0350000001490116;
   y[63] = 0.0350000001490116;
   y[67] = 0.0350000001490116;
   y[71] = 0.0350000001490116;
   y[75] = 0.0350000001490116;
   y[79] = 0.0399999991059303;
   y[83] = 0.0399999991059303;
   y[87] = 0.0399999991059303;
   y[91] = 0.0399999991059303;
   y[95] = 0.0399999991059303;
   y[99] = 0.00999999977648258;
   y[103] = 0.00999999977648258;
   y[107] = 0.00999999977648258;
   y[111] = 0.00999999977648258;
   y[115] = 0.00999999977648258;
   y[119] = 0.00999999977648258;
   y[123] = 0.00999999977648258;
   y[127] = 0.00999999977648258;
   y[131] = 0.00999999977648258;
   y[135] = 0.00999999977648258;
   y[139] = 0.00999999977648258;
   y[143] = 0.00999999977648258;
   y[147] = 0.00999999977648258;
   y[151] = 0.00999999977648258;
   y[155] = 0.00999999977648258;
   y[156] = 0.;
   y[157] = 0.;
   y[158] = 0.41499999165535;
   y[159] = 0.365000009536743;
   y[160] = 0.;
   y[161] = 0.1535;
   y[162] = 0.698;
   y[163] = 0.0500000007450581;
   y[167] = 0.109999999403954;
   y[171] = 0.0599999986588955;
   y[175] = 0.0649999976158142;
   y[179] = 0.0399999991059303;
   y[183] = 0.0899999961256981;


        Debug output;

        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[0],
                y[1],
                y[2],
                y[3]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[4],
                y[5],
                y[6],
                y[7]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[8],
                y[9],
                y[10],
                y[11]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[12],
                y[13],
                y[14],
                y[15]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[16],
                y[17],
                y[18],
                y[19]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[20],
                y[21],
                y[22],
                y[23]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[24],
                y[25],
                y[26],
                y[27]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[28],
                y[29],
                y[30],
                y[31]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[32],
                y[33],
                y[34],
                y[35]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[36],
                y[37],
                y[38],
                y[39]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[40],
                y[41],
                y[42],
                y[43]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[44],
                y[45],
                y[46],
                y[47]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[48],
                y[49],
                y[50],
                y[51]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[52],
                y[53],
                y[54],
                y[55]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[56],
                y[57],
                y[58],
                y[59]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[60],
                y[61],
                y[62],
                y[63]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[64],
                y[65],
                y[66],
                y[67]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[68],
                y[69],
                y[70],
                y[71]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[72],
                y[73],
                y[74],
                y[75]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[76],
                y[77],
                y[78],
                y[79]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[80],
                y[81],
                y[82],
                y[83]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[84],
                y[85],
                y[86],
                y[87]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[88],
                y[89],
                y[90],
                y[91]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[92],
                y[93],
                y[94],
                y[95]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[96],
                y[97],
                y[98],
                y[99]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[100],
                y[101],
                y[102],
                y[103]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[104],
                y[105],
                y[106],
                y[107]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[108],
                y[109],
                y[110],
                y[111]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[112],
                y[113],
                y[114],
                y[115]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[116],
                y[117],
                y[118],
                y[119]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[120],
                y[121],
                y[122],
                y[123]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[124],
                y[125],
                y[126],
                y[127]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[128],
                y[129],
                y[130],
                y[131]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[132],
                y[133],
                y[134],
                y[135]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[136],
                y[137],
                y[138],
                y[139]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[140],
                y[141],
                y[142],
                y[143]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[144],
                y[145],
                y[146],
                y[147]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[148],
                y[149],
                y[150],
                y[151]));
        
        output.first.emplace_back(
            sphere_environment_get_collisions<decltype(x[0])>(
                environment,
                y[152],
                y[153],
                y[154],
                y[155]));
        

        
        
        
        
        
        

        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(0, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(0, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(1, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(1, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(2, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(2, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(3, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(3, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(4, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(4, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(5, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(5, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(6, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(6, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(7, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(7, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(8, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(8, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(9, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(9, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(10, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(10, 18);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[68 ],
                                                         y[69 ],
                                                         y[70 ],
                                                         y[71 ]))
        {
            output.second.emplace_back(11, 17);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[72 ],
                                                         y[73 ],
                                                         y[74 ],
                                                         y[75 ]))
        {
            output.second.emplace_back(11, 18);
        }

        
        
        
        
        
        
        
        

        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(0, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(0, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(1, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(1, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(2, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(2, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(3, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(3, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(4, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(4, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(5, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(5, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(6, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(6, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(7, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(7, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(8, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(8, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(9, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(9, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(10, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(10, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(11, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(11, 20);
        }

        
        
        
        
        
        
        
        

        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(0, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(1, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(2, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(3, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(4, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(5, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(6, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(7, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(8, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(9, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(10, 21);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[84 ],
                                                         y[85 ],
                                                         y[86 ],
                                                         y[87 ]))
        {
            output.second.emplace_back(11, 21);
        }

        
        
        
        
        
        
        
        

        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(0, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(0, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(0, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(0, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(0, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(0, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(0, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(0, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(0, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(0, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(0, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(0, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(0, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(0, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(0, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(0, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                         y[1 ],
                                                         y[2 ],
                                                         y[3 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(0, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(1, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(1, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(1, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(1, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(1, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(1, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(1, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(1, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(1, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(1, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(1, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(1, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(1, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(1, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(1, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(1, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                         y[5 ],
                                                         y[6 ],
                                                         y[7 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(1, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(2, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(2, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(2, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(2, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(2, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(2, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(2, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(2, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(2, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(2, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(2, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(2, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(2, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(2, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(2, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(2, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                         y[9 ],
                                                         y[10 ],
                                                         y[11 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(2, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(3, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(3, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(3, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(3, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(3, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(3, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(3, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(3, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(3, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(3, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(3, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(3, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(3, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(3, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(3, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(3, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                         y[13 ],
                                                         y[14 ],
                                                         y[15 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(3, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(4, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(4, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(4, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(4, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(4, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(4, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(4, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(4, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(4, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(4, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(4, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(4, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(4, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(4, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(4, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(4, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                         y[17 ],
                                                         y[18 ],
                                                         y[19 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(4, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(5, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(5, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(5, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(5, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(5, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(5, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(5, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(5, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(5, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(5, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(5, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(5, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(5, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(5, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(5, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(5, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                         y[21 ],
                                                         y[22 ],
                                                         y[23 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(5, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(6, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(6, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(6, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(6, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(6, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(6, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(6, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(6, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(6, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(6, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(6, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(6, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(6, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(6, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(6, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(6, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                         y[25 ],
                                                         y[26 ],
                                                         y[27 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(6, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(7, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(7, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(7, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(7, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(7, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(7, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(7, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(7, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(7, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(7, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(7, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(7, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(7, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(7, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(7, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(7, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                         y[29 ],
                                                         y[30 ],
                                                         y[31 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(7, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(8, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(8, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(8, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(8, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(8, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(8, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(8, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(8, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(8, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(8, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(8, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(8, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(8, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(8, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(8, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(8, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                         y[33 ],
                                                         y[34 ],
                                                         y[35 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(8, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(9, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(9, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(9, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(9, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(9, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(9, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(9, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(9, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(9, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(9, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(9, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(9, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(9, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(9, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(9, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(9, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                         y[37 ],
                                                         y[38 ],
                                                         y[39 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(9, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(10, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(10, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(10, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(10, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(10, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(10, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(10, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(10, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(10, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(10, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(10, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(10, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(10, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(10, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(10, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(10, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                         y[41 ],
                                                         y[42 ],
                                                         y[43 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(10, 38);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(11, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(11, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(11, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(11, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(11, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(11, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(11, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(11, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(11, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(11, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(11, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(11, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(11, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(11, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(11, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(11, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                         y[45 ],
                                                         y[46 ],
                                                         y[47 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(11, 38);
        }

        
        
        
        
        
        
        
        

        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[88 ],
                                                         y[89 ],
                                                         y[90 ],
                                                         y[91 ]))
        {
            output.second.emplace_back(12, 22);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[92 ],
                                                         y[93 ],
                                                         y[94 ],
                                                         y[95 ]))
        {
            output.second.emplace_back(12, 23);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[96 ],
                                                         y[97 ],
                                                         y[98 ],
                                                         y[99 ]))
        {
            output.second.emplace_back(12, 24);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[100 ],
                                                         y[101 ],
                                                         y[102 ],
                                                         y[103 ]))
        {
            output.second.emplace_back(12, 25);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[104 ],
                                                         y[105 ],
                                                         y[106 ],
                                                         y[107 ]))
        {
            output.second.emplace_back(12, 26);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[108 ],
                                                         y[109 ],
                                                         y[110 ],
                                                         y[111 ]))
        {
            output.second.emplace_back(12, 27);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[112 ],
                                                         y[113 ],
                                                         y[114 ],
                                                         y[115 ]))
        {
            output.second.emplace_back(12, 28);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[116 ],
                                                         y[117 ],
                                                         y[118 ],
                                                         y[119 ]))
        {
            output.second.emplace_back(12, 29);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[120 ],
                                                         y[121 ],
                                                         y[122 ],
                                                         y[123 ]))
        {
            output.second.emplace_back(12, 30);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[124 ],
                                                         y[125 ],
                                                         y[126 ],
                                                         y[127 ]))
        {
            output.second.emplace_back(12, 31);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[128 ],
                                                         y[129 ],
                                                         y[130 ],
                                                         y[131 ]))
        {
            output.second.emplace_back(12, 32);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[132 ],
                                                         y[133 ],
                                                         y[134 ],
                                                         y[135 ]))
        {
            output.second.emplace_back(12, 33);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[136 ],
                                                         y[137 ],
                                                         y[138 ],
                                                         y[139 ]))
        {
            output.second.emplace_back(12, 34);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[140 ],
                                                         y[141 ],
                                                         y[142 ],
                                                         y[143 ]))
        {
            output.second.emplace_back(12, 35);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[144 ],
                                                         y[145 ],
                                                         y[146 ],
                                                         y[147 ]))
        {
            output.second.emplace_back(12, 36);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[148 ],
                                                         y[149 ],
                                                         y[150 ],
                                                         y[151 ]))
        {
            output.second.emplace_back(12, 37);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                         y[49 ],
                                                         y[50 ],
                                                         y[51 ],
                                                         y[152 ],
                                                         y[153 ],
                                                         y[154 ],
                                                         y[155 ]))
        {
            output.second.emplace_back(12, 38);
        }

        
        
        
        
        
        
        
        

        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[52 ],
                                                         y[53 ],
                                                         y[54 ],
                                                         y[55 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(13, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[52 ],
                                                         y[53 ],
                                                         y[54 ],
                                                         y[55 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(13, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[56 ],
                                                         y[57 ],
                                                         y[58 ],
                                                         y[59 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(14, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[56 ],
                                                         y[57 ],
                                                         y[58 ],
                                                         y[59 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(14, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[60 ],
                                                         y[61 ],
                                                         y[62 ],
                                                         y[63 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(15, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[60 ],
                                                         y[61 ],
                                                         y[62 ],
                                                         y[63 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(15, 20);
        }

        
        
        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[64 ],
                                                         y[65 ],
                                                         y[66 ],
                                                         y[67 ],
                                                         y[76 ],
                                                         y[77 ],
                                                         y[78 ],
                                                         y[79 ]))
        {
            output.second.emplace_back(16, 19);
        }

        

        
        

        if (sphere_sphere_self_collision<decltype(x[0])>(y[64 ],
                                                         y[65 ],
                                                         y[66 ],
                                                         y[67 ],
                                                         y[80 ],
                                                         y[81 ],
                                                         y[82 ],
                                                         y[83 ]))
        {
            output.second.emplace_back(16, 20);
        }

        
        
        

        return output;
    }

    template <std::size_t rake>
        static inline bool fkcc(
            const vamp::collision::Environment<FloatVector<rake>> &environment,
            const ConfigurationBlock<rake> &x) noexcept
    {
        std::array<FloatVector<rake, 1>, 33> v;
        std::array<FloatVector<rake, 1>, 184> y;

           v[0] = sin(x[0]);
   v[1] = cos(x[1]);
   v[2] = v[0] * v[1];
   v[3] = cos(x[2]);
   v[4] = -1. * -1. * (1. - v[3]) + v[3];
   v[5] = v[2] * v[4];
   y[64] = -0.0662500000000008 * v[2];
   y[52] = -0.05 * v[5] + y[64];
   v[2] = -1. * sin(x[1]);
   v[6] = 0. - v[2];
   v[7] = v[6] * v[4];
   y[65] = 0.1535 + -0.0662500000000008 * v[6];
   y[53] = -0.05 * v[7] + y[65];
   v[6] = cos(x[0]);
   v[8] = v[6] * v[1];
   v[4] = v[8] * v[4];
   y[66] = 0.698 + -0.0662500000000008 * v[8];
   y[54] = -0.05 * v[4] + y[66];
   y[56] = -0.1 * v[5] + y[64];
   y[57] = -0.1 * v[7] + y[65];
   y[58] = -0.1 * v[4] + y[66];
   y[60] = -0.15 * v[5] + y[64];
   y[61] = -0.15 * v[7] + y[65];
   y[62] = -0.15 * v[4] + y[66];
   v[8] = -1. * -1. * (1. - v[1]) + v[1];
   v[9] = v[6] * v[8];
   v[10] = v[0] * v[2];
   v[11] = -1. * sin(x[2]);
   v[12] = v[9] * v[3] + v[10] * v[11];
   v[13] = -1. * sin(x[3]);
   v[14] = cos(x[3]);
   v[15] = v[12] * v[13] + v[5] * v[14];
   v[16] = y[64] + -0.15375 * v[5];
   y[68] = -0.1 * v[15] + v[16];
   v[17] = v[1] * v[11];
   v[18] = v[17] * v[13] + v[7] * v[14];
   v[19] = y[65] + -0.15375 * v[7];
   y[69] = -0.1 * v[18] + v[19];
   v[8] = (- v[0]) * v[8];
   v[6] = v[6] * v[2];
   v[2] = v[8] * v[3] + v[6] * v[11];
   v[0] = v[2] * v[13] + v[4] * v[14];
   v[20] = y[66] + -0.15375 * v[4];
   y[70] = -0.1 * v[0] + v[20];
   y[72] = -0.05 * v[15] + v[16];
   y[73] = -0.05 * v[18] + v[19];
   y[74] = -0.05 * v[0] + v[20];
   y[76] = v[16] + -0.0955000000000005 * v[15];
   y[77] = v[19] + -0.0955000000000005 * v[18];
   y[78] = v[20] + -0.0955000000000005 * v[0];
   v[21] = cos(x[4]);
   v[22] = -1. * -1. * (1. - v[21]) + v[21];
   v[23] = v[15] * v[22];
   y[80] = -0.05 * v[23] + y[76];
   v[24] = v[18] * v[22];
   y[81] = -0.05 * v[24] + y[77];
   v[22] = v[0] * v[22];
   y[82] = -0.05 * v[22] + y[78];
   y[84] = y[76] + -0.120499999999998 * v[23];
   y[85] = y[77] + -0.120499999999998 * v[24];
   y[86] = y[78] + -0.120499999999998 * v[22];
   v[13] = 0. - v[13];
   v[12] = v[12] * v[14] + v[5] * v[13];
   v[11] = 0. - v[11];
   v[25] = -1. * -1. * (1. - v[14]) + v[14];
   v[10] = (v[9] * v[11] + v[10] * v[3]) * v[25];
   v[9] = -1. * sin(x[4]);
   v[26] = sin(x[6]);
   v[27] = 0. - v[9];
   v[28] = v[12] * v[27] + v[10] * v[21];
   v[29] = sin(x[5]);
   v[30] = - v[29];
   v[31] = cos(x[5]);
   v[32] = cos(x[6]);
   v[10] = (v[12] * v[21] + v[10] * v[9]) * v[26] + (v[28] * v[30] + v[23] * v[31]) * v[32];
   y[88] = -0.08 * v[10] + y[84];
   v[17] = v[17] * v[14] + v[7] * v[13];
   v[1] = v[1] * v[3] * v[25];
   v[12] = v[17] * v[27] + v[1] * v[21];
   v[1] = (v[17] * v[21] + v[1] * v[9]) * v[26] + (v[12] * v[30] + v[24] * v[31]) * v[32];
   y[89] = -0.08 * v[1] + y[85];
   v[13] = v[2] * v[14] + v[4] * v[13];
   v[25] = (v[8] * v[11] + v[6] * v[3]) * v[25];
   v[27] = v[13] * v[27] + v[25] * v[21];
   v[25] = (v[13] * v[21] + v[25] * v[9]) * v[26] + (v[27] * v[30] + v[22] * v[31]) * v[32];
   y[90] = -0.08 * v[25] + y[86];
   y[92] = -0.18 * v[10] + y[84];
   y[93] = -0.18 * v[1] + y[85];
   y[94] = -0.18 * v[25] + y[86];
   y[96] = -0.12 * v[10] + y[84];
   y[97] = -0.12 * v[1] + y[85];
   y[98] = -0.12 * v[25] + y[86];
   v[28] = v[28] * v[31] + v[23] * v[29];
   y[100] = 0.01 * v[28] + -0.12 * v[10] + y[84];
   v[12] = v[12] * v[31] + v[24] * v[29];
   y[101] = 0.01 * v[12] + -0.12 * v[1] + y[85];
   v[27] = v[27] * v[31] + v[22] * v[29];
   y[102] = 0.01 * v[27] + -0.12 * v[25] + y[86];
   y[104] = 0.02 * v[28] + -0.12 * v[10] + y[84];
   y[105] = 0.02 * v[12] + -0.12 * v[1] + y[85];
   y[106] = 0.02 * v[27] + -0.12 * v[25] + y[86];
   y[108] = 0.03 * v[28] + -0.12 * v[10] + y[84];
   y[109] = 0.03 * v[12] + -0.12 * v[1] + y[85];
   y[110] = 0.03 * v[27] + -0.12 * v[25] + y[86];
   y[112] = 0.04 * v[28] + -0.12 * v[10] + y[84];
   y[113] = 0.04 * v[12] + -0.12 * v[1] + y[85];
   y[114] = 0.04 * v[27] + -0.12 * v[25] + y[86];
   y[116] = 0.05 * v[28] + -0.12 * v[10] + y[84];
   y[117] = 0.05 * v[12] + -0.12 * v[1] + y[85];
   y[118] = 0.05 * v[27] + -0.12 * v[25] + y[86];
   y[120] = 0.06 * v[28] + -0.12 * v[10] + y[84];
   y[121] = 0.06 * v[12] + -0.12 * v[1] + y[85];
   y[122] = 0.06 * v[27] + -0.12 * v[25] + y[86];
   y[124] = 0.07 * v[28] + -0.12 * v[10] + y[84];
   y[125] = 0.07 * v[12] + -0.12 * v[1] + y[85];
   y[126] = 0.07 * v[27] + -0.12 * v[25] + y[86];
   y[128] = -0.01 * v[28] + -0.12 * v[10] + y[84];
   y[129] = -0.01 * v[12] + -0.12 * v[1] + y[85];
   y[130] = -0.01 * v[27] + -0.12 * v[25] + y[86];
   y[132] = -0.02 * v[28] + -0.12 * v[10] + y[84];
   y[133] = -0.02 * v[12] + -0.12 * v[1] + y[85];
   y[134] = -0.02 * v[27] + -0.12 * v[25] + y[86];
   y[136] = -0.03 * v[28] + -0.12 * v[10] + y[84];
   y[137] = -0.03 * v[12] + -0.12 * v[1] + y[85];
   y[138] = -0.03 * v[27] + -0.12 * v[25] + y[86];
   y[140] = -0.04 * v[28] + -0.12 * v[10] + y[84];
   y[141] = -0.04 * v[12] + -0.12 * v[1] + y[85];
   y[142] = -0.04 * v[27] + -0.12 * v[25] + y[86];
   y[144] = -0.05 * v[28] + -0.12 * v[10] + y[84];
   y[145] = -0.05 * v[12] + -0.12 * v[1] + y[85];
   y[146] = -0.05 * v[27] + -0.12 * v[25] + y[86];
   y[148] = -0.06 * v[28] + -0.12 * v[10] + y[84];
   y[149] = -0.06 * v[12] + -0.12 * v[1] + y[85];
   y[150] = -0.06 * v[27] + -0.12 * v[25] + y[86];
   y[152] = -0.07 * v[28] + -0.12 * v[10] + y[84];
   y[153] = -0.07 * v[12] + -0.12 * v[1] + y[85];
   y[154] = -0.07 * v[27] + -0.12 * v[25] + y[86];
   y[164] = -0.0750000029802322 * v[5] + y[64];
   y[165] = -0.0750000029802322 * v[7] + y[65];
   y[166] = -0.0750000029802322 * v[4] + y[66];
   y[168] = -0.0750000029802322 * v[15] + v[16];
   y[169] = -0.0750000029802322 * v[18] + v[19];
   y[170] = -0.0750000029802322 * v[0] + v[20];
   y[172] = -0.025000000372529 * v[23] + y[76];
   y[173] = -0.025000000372529 * v[24] + y[77];
   y[174] = -0.025000000372529 * v[22] + y[78];
   y[180] = -0.129999995231628 * v[10] + y[84];
   y[181] = -0.129999995231628 * v[1] + y[85];
   y[182] = -0.129999995231628 * v[25] + y[86];
   // variable duplicates: 3
   y[176] = y[84];
   y[177] = y[85];
   y[178] = y[86];
   // dependent variables without operations
   y[0] = 0.;
   y[1] = 0.;
   y[2] = 0.1;
   y[3] = 0.0500000007450581;
   y[4] = 0.;
   y[5] = 0.;
   y[6] = 0.15;
   y[7] = 0.0500000007450581;
   y[8] = 0.;
   y[9] = 0.;
   y[10] = 0.2;
   y[11] = 0.0500000007450581;
   y[12] = 0.;
   y[13] = 0.;
   y[14] = 0.25;
   y[15] = 0.0500000007450581;
   y[16] = 0.;
   y[17] = 0.;
   y[18] = 0.3;
   y[19] = 0.0500000007450581;
   y[20] = 0.;
   y[21] = 0.;
   y[22] = 0.35;
   y[23] = 0.0500000007450581;
   y[24] = 0.;
   y[25] = 0.;
   y[26] = 0.4;
   y[27] = 0.0500000007450581;
   y[28] = 0.;
   y[29] = 0.;
   y[30] = 0.45;
   y[31] = 0.0500000007450581;
   y[32] = 0.;
   y[33] = 0.;
   y[34] = 0.5;
   y[35] = 0.0500000007450581;
   y[36] = 0.;
   y[37] = 0.;
   y[38] = 0.55;
   y[39] = 0.0500000007450581;
   y[40] = 0.;
   y[41] = 0.;
   y[42] = 0.6;
   y[43] = 0.0500000007450581;
   y[44] = 0.;
   y[45] = 0.;
   y[46] = 0.68;
   y[47] = 0.100000001490116;
   y[48] = 0.;
   y[49] = 0.1535;
   y[50] = 0.698;
   y[51] = 0.0500000007450581;
   y[55] = 0.0399999991059303;
   y[59] = 0.0350000001490116;
   y[63] = 0.0350000001490116;
   y[67] = 0.0350000001490116;
   y[71] = 0.0350000001490116;
   y[75] = 0.0350000001490116;
   y[79] = 0.0399999991059303;
   y[83] = 0.0399999991059303;
   y[87] = 0.0399999991059303;
   y[91] = 0.0399999991059303;
   y[95] = 0.0399999991059303;
   y[99] = 0.00999999977648258;
   y[103] = 0.00999999977648258;
   y[107] = 0.00999999977648258;
   y[111] = 0.00999999977648258;
   y[115] = 0.00999999977648258;
   y[119] = 0.00999999977648258;
   y[123] = 0.00999999977648258;
   y[127] = 0.00999999977648258;
   y[131] = 0.00999999977648258;
   y[135] = 0.00999999977648258;
   y[139] = 0.00999999977648258;
   y[143] = 0.00999999977648258;
   y[147] = 0.00999999977648258;
   y[151] = 0.00999999977648258;
   y[155] = 0.00999999977648258;
   y[156] = 0.;
   y[157] = 0.;
   y[158] = 0.41499999165535;
   y[159] = 0.365000009536743;
   y[160] = 0.;
   y[161] = 0.1535;
   y[162] = 0.698;
   y[163] = 0.0500000007450581;
   y[167] = 0.109999999403954;
   y[171] = 0.0599999986588955;
   y[175] = 0.0649999976158142;
   y[179] = 0.0399999991059303;
   y[183] = 0.0899999961256981;

        





//
// environment vs. robot collisions
//

// openarm_left_ee_base_link
if (sphere_environment_in_collision(environment,
                                    y[180],
                                    y[181],
                                    y[182],
                                    y[183]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[88],
                                        y[89],
                                        y[90],
                                        y[91]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[92],
                                        y[93],
                                        y[94],
                                        y[95]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[96],
                                        y[97],
                                        y[98],
                                        y[99]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[100],
                                        y[101],
                                        y[102],
                                        y[103]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[104],
                                        y[105],
                                        y[106],
                                        y[107]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[108],
                                        y[109],
                                        y[110],
                                        y[111]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[112],
                                        y[113],
                                        y[114],
                                        y[115]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[116],
                                        y[117],
                                        y[118],
                                        y[119]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[120],
                                        y[121],
                                        y[122],
                                        y[123]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[124],
                                        y[125],
                                        y[126],
                                        y[127]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[128],
                                        y[129],
                                        y[130],
                                        y[131]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[132],
                                        y[133],
                                        y[134],
                                        y[135]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[136],
                                        y[137],
                                        y[138],
                                        y[139]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[140],
                                        y[141],
                                        y[142],
                                        y[143]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[144],
                                        y[145],
                                        y[146],
                                        y[147]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[148],
                                        y[149],
                                        y[150],
                                        y[151]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[152],
                                        y[153],
                                        y[154],
                                        y[155]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link6
if (sphere_environment_in_collision(environment,
                                    y[176],
                                    y[177],
                                    y[178],
                                    y[179]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[84],
                                        y[85],
                                        y[86],
                                        y[87]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link5
if (sphere_environment_in_collision(environment,
                                    y[172],
                                    y[173],
                                    y[174],
                                    y[175]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[76],
                                        y[77],
                                        y[78],
                                        y[79]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[80],
                                        y[81],
                                        y[82],
                                        y[83]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link4
if (sphere_environment_in_collision(environment,
                                    y[168],
                                    y[169],
                                    y[170],
                                    y[171]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[68],
                                        y[69],
                                        y[70],
                                        y[71]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[72],
                                        y[73],
                                        y[74],
                                        y[75]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link3
if (sphere_environment_in_collision(environment,
                                    y[164],
                                    y[165],
                                    y[166],
                                    y[167]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[52],
                                        y[53],
                                        y[54],
                                        y[55]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[56],
                                        y[57],
                                        y[58],
                                        y[59]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[60],
                                        y[61],
                                        y[62],
                                        y[63]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[64],
                                        y[65],
                                        y[66],
                                        y[67]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link2
if (sphere_environment_in_collision(environment,
                                    y[160],
                                    y[161],
                                    y[162],
                                    y[163]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[48],
                                        y[49],
                                        y[50],
                                        y[51]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_body_link0
if (sphere_environment_in_collision(environment,
                                    y[156],
                                    y[157],
                                    y[158],
                                    y[159]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[0],
                                        y[1],
                                        y[2],
                                        y[3]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[4],
                                        y[5],
                                        y[6],
                                        y[7]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[8],
                                        y[9],
                                        y[10],
                                        y[11]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[12],
                                        y[13],
                                        y[14],
                                        y[15]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[16],
                                        y[17],
                                        y[18],
                                        y[19]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[20],
                                        y[21],
                                        y[22],
                                        y[23]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[24],
                                        y[25],
                                        y[26],
                                        y[27]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[28],
                                        y[29],
                                        y[30],
                                        y[31]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[32],
                                        y[33],
                                        y[34],
                                        y[35]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[36],
                                        y[37],
                                        y[38],
                                        y[39]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[40],
                                        y[41],
                                        y[42],
                                        y[43]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[44],
                                        y[45],
                                        y[46],
                                        y[47]))
    {
        return false;
    }
    
}



//
// robot self-collisions
//












// openarm_body_link0 vs. openarm_left_link4
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[168],
                                                 y[169],
                                                 y[170],
                                                 y[171]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
}











// openarm_body_link0 vs. openarm_left_link5
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[172],
                                                 y[173],
                                                 y[174],
                                                 y[175]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
}











// openarm_body_link0 vs. openarm_left_link6
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[176],
                                                 y[177],
                                                 y[178],
                                                 y[179]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
}











// openarm_body_link0 vs. openarm_left_ee_base_link
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[180],
                                                 y[181],
                                                 y[182],
                                                 y[183]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
}











// openarm_left_link2 vs. openarm_left_ee_base_link
if (sphere_sphere_self_collision<decltype(x[0])>(y[160],
                                                 y[161],
                                                 y[162],
                                                 y[163],
                                                 y[180],
                                                 y[181],
                                                 y[182],
                                                 y[183]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
}











// openarm_left_link3 vs. openarm_left_link5
if (sphere_sphere_self_collision<decltype(x[0])>(y[164],
                                                 y[165],
                                                 y[166],
                                                 y[167],
                                                 y[172],
                                                 y[173],
                                                 y[174],
                                                 y[175]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[52 ],
                                                     y[53 ],
                                                     y[54 ],
                                                     y[55 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[52 ],
                                                     y[53 ],
                                                     y[54 ],
                                                     y[55 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[56 ],
                                                     y[57 ],
                                                     y[58 ],
                                                     y[59 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[56 ],
                                                     y[57 ],
                                                     y[58 ],
                                                     y[59 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[60 ],
                                                     y[61 ],
                                                     y[62 ],
                                                     y[63 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[60 ],
                                                     y[61 ],
                                                     y[62 ],
                                                     y[63 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[64 ],
                                                     y[65 ],
                                                     y[66 ],
                                                     y[67 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[64 ],
                                                     y[65 ],
                                                     y[66 ],
                                                     y[67 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
}




        return true;
    }

    template <std::size_t rake>
    static inline bool fkcc_attach(
        const vamp::collision::Environment<FloatVector<rake>> &environment,
        const ConfigurationBlock<rake> &x) noexcept
    {
        std::array<FloatVector<rake, 1>, 34> v;
        std::array<FloatVector<rake, 1>, 196> y;

           v[0] = sin(x[0]);
   v[1] = cos(x[1]);
   v[2] = v[0] * v[1];
   v[3] = cos(x[2]);
   v[4] = -1. * -1. * (1. - v[3]) + v[3];
   v[5] = v[2] * v[4];
   y[64] = -0.0662500000000008 * v[2];
   y[52] = -0.05 * v[5] + y[64];
   v[2] = -1. * sin(x[1]);
   v[6] = 0. - v[2];
   v[7] = v[6] * v[4];
   y[65] = 0.1535 + -0.0662500000000008 * v[6];
   y[53] = -0.05 * v[7] + y[65];
   v[6] = cos(x[0]);
   v[8] = v[6] * v[1];
   v[4] = v[8] * v[4];
   y[66] = 0.698 + -0.0662500000000008 * v[8];
   y[54] = -0.05 * v[4] + y[66];
   y[56] = -0.1 * v[5] + y[64];
   y[57] = -0.1 * v[7] + y[65];
   y[58] = -0.1 * v[4] + y[66];
   y[60] = -0.15 * v[5] + y[64];
   y[61] = -0.15 * v[7] + y[65];
   y[62] = -0.15 * v[4] + y[66];
   v[8] = -1. * -1. * (1. - v[1]) + v[1];
   v[9] = v[6] * v[8];
   v[10] = v[0] * v[2];
   v[11] = -1. * sin(x[2]);
   v[12] = v[9] * v[3] + v[10] * v[11];
   v[13] = -1. * sin(x[3]);
   v[14] = cos(x[3]);
   v[15] = v[12] * v[13] + v[5] * v[14];
   v[16] = y[64] + -0.15375 * v[5];
   y[68] = -0.1 * v[15] + v[16];
   v[17] = v[1] * v[11];
   v[18] = v[17] * v[13] + v[7] * v[14];
   v[19] = y[65] + -0.15375 * v[7];
   y[69] = -0.1 * v[18] + v[19];
   v[8] = (- v[0]) * v[8];
   v[6] = v[6] * v[2];
   v[2] = v[8] * v[3] + v[6] * v[11];
   v[0] = v[2] * v[13] + v[4] * v[14];
   v[20] = y[66] + -0.15375 * v[4];
   y[70] = -0.1 * v[0] + v[20];
   y[72] = -0.05 * v[15] + v[16];
   y[73] = -0.05 * v[18] + v[19];
   y[74] = -0.05 * v[0] + v[20];
   y[76] = v[16] + -0.0955000000000005 * v[15];
   y[77] = v[19] + -0.0955000000000005 * v[18];
   y[78] = v[20] + -0.0955000000000005 * v[0];
   v[21] = cos(x[4]);
   v[22] = -1. * -1. * (1. - v[21]) + v[21];
   v[23] = v[15] * v[22];
   y[80] = -0.05 * v[23] + y[76];
   v[24] = v[18] * v[22];
   y[81] = -0.05 * v[24] + y[77];
   v[22] = v[0] * v[22];
   y[82] = -0.05 * v[22] + y[78];
   y[84] = y[76] + -0.120499999999998 * v[23];
   y[85] = y[77] + -0.120499999999998 * v[24];
   y[86] = y[78] + -0.120499999999998 * v[22];
   v[13] = 0. - v[13];
   v[12] = v[12] * v[14] + v[5] * v[13];
   v[11] = 0. - v[11];
   v[25] = -1. * -1. * (1. - v[14]) + v[14];
   v[10] = (v[9] * v[11] + v[10] * v[3]) * v[25];
   v[9] = -1. * sin(x[4]);
   v[26] = v[12] * v[21] + v[10] * v[9];
   v[27] = sin(x[6]);
   v[28] = 0. - v[9];
   v[10] = v[12] * v[28] + v[10] * v[21];
   v[12] = sin(x[5]);
   v[29] = - v[12];
   v[30] = cos(x[5]);
   v[31] = v[10] * v[29] + v[23] * v[30];
   v[32] = cos(x[6]);
   y[193] = v[26] * v[27] + v[31] * v[32];
   y[88] = -0.08 * y[193] + y[84];
   v[17] = v[17] * v[14] + v[7] * v[13];
   v[1] = v[1] * v[3] * v[25];
   v[33] = v[17] * v[21] + v[1] * v[9];
   v[1] = v[17] * v[28] + v[1] * v[21];
   v[17] = v[1] * v[29] + v[24] * v[30];
   y[194] = v[33] * v[27] + v[17] * v[32];
   y[89] = -0.08 * y[194] + y[85];
   v[13] = v[2] * v[14] + v[4] * v[13];
   v[25] = (v[8] * v[11] + v[6] * v[3]) * v[25];
   v[9] = v[13] * v[21] + v[25] * v[9];
   v[25] = v[13] * v[28] + v[25] * v[21];
   v[29] = v[25] * v[29] + v[22] * v[30];
   y[195] = v[9] * v[27] + v[29] * v[32];
   y[90] = -0.08 * y[195] + y[86];
   y[92] = -0.18 * y[193] + y[84];
   y[93] = -0.18 * y[194] + y[85];
   y[94] = -0.18 * y[195] + y[86];
   y[96] = -0.12 * y[193] + y[84];
   y[97] = -0.12 * y[194] + y[85];
   y[98] = -0.12 * y[195] + y[86];
   y[190] = v[10] * v[30] + v[23] * v[12];
   y[100] = 0.01 * y[190] + -0.12 * y[193] + y[84];
   y[191] = v[1] * v[30] + v[24] * v[12];
   y[101] = 0.01 * y[191] + -0.12 * y[194] + y[85];
   y[192] = v[25] * v[30] + v[22] * v[12];
   y[102] = 0.01 * y[192] + -0.12 * y[195] + y[86];
   y[104] = 0.02 * y[190] + -0.12 * y[193] + y[84];
   y[105] = 0.02 * y[191] + -0.12 * y[194] + y[85];
   y[106] = 0.02 * y[192] + -0.12 * y[195] + y[86];
   y[108] = 0.03 * y[190] + -0.12 * y[193] + y[84];
   y[109] = 0.03 * y[191] + -0.12 * y[194] + y[85];
   y[110] = 0.03 * y[192] + -0.12 * y[195] + y[86];
   y[112] = 0.04 * y[190] + -0.12 * y[193] + y[84];
   y[113] = 0.04 * y[191] + -0.12 * y[194] + y[85];
   y[114] = 0.04 * y[192] + -0.12 * y[195] + y[86];
   y[116] = 0.05 * y[190] + -0.12 * y[193] + y[84];
   y[117] = 0.05 * y[191] + -0.12 * y[194] + y[85];
   y[118] = 0.05 * y[192] + -0.12 * y[195] + y[86];
   y[120] = 0.06 * y[190] + -0.12 * y[193] + y[84];
   y[121] = 0.06 * y[191] + -0.12 * y[194] + y[85];
   y[122] = 0.06 * y[192] + -0.12 * y[195] + y[86];
   y[124] = 0.07 * y[190] + -0.12 * y[193] + y[84];
   y[125] = 0.07 * y[191] + -0.12 * y[194] + y[85];
   y[126] = 0.07 * y[192] + -0.12 * y[195] + y[86];
   y[128] = -0.01 * y[190] + -0.12 * y[193] + y[84];
   y[129] = -0.01 * y[191] + -0.12 * y[194] + y[85];
   y[130] = -0.01 * y[192] + -0.12 * y[195] + y[86];
   y[132] = -0.02 * y[190] + -0.12 * y[193] + y[84];
   y[133] = -0.02 * y[191] + -0.12 * y[194] + y[85];
   y[134] = -0.02 * y[192] + -0.12 * y[195] + y[86];
   y[136] = -0.03 * y[190] + -0.12 * y[193] + y[84];
   y[137] = -0.03 * y[191] + -0.12 * y[194] + y[85];
   y[138] = -0.03 * y[192] + -0.12 * y[195] + y[86];
   y[140] = -0.04 * y[190] + -0.12 * y[193] + y[84];
   y[141] = -0.04 * y[191] + -0.12 * y[194] + y[85];
   y[142] = -0.04 * y[192] + -0.12 * y[195] + y[86];
   y[144] = -0.05 * y[190] + -0.12 * y[193] + y[84];
   y[145] = -0.05 * y[191] + -0.12 * y[194] + y[85];
   y[146] = -0.05 * y[192] + -0.12 * y[195] + y[86];
   y[148] = -0.06 * y[190] + -0.12 * y[193] + y[84];
   y[149] = -0.06 * y[191] + -0.12 * y[194] + y[85];
   y[150] = -0.06 * y[192] + -0.12 * y[195] + y[86];
   y[152] = -0.07 * y[190] + -0.12 * y[193] + y[84];
   y[153] = -0.07 * y[191] + -0.12 * y[194] + y[85];
   y[154] = -0.07 * y[192] + -0.12 * y[195] + y[86];
   y[164] = -0.0750000029802322 * v[5] + y[64];
   y[165] = -0.0750000029802322 * v[7] + y[65];
   y[166] = -0.0750000029802322 * v[4] + y[66];
   y[168] = -0.0750000029802322 * v[15] + v[16];
   y[169] = -0.0750000029802322 * v[18] + v[19];
   y[170] = -0.0750000029802322 * v[0] + v[20];
   y[172] = -0.025000000372529 * v[23] + y[76];
   y[173] = -0.025000000372529 * v[24] + y[77];
   y[174] = -0.025000000372529 * v[22] + y[78];
   y[180] = -0.129999995231628 * y[193] + y[84];
   y[181] = -0.129999995231628 * y[194] + y[85];
   y[182] = -0.129999995231628 * y[195] + y[86];
   v[27] = - v[27];
   y[187] = v[26] * v[32] + v[31] * v[27];
   y[188] = v[33] * v[32] + v[17] * v[27];
   y[189] = v[9] * v[32] + v[29] * v[27];
   // variable duplicates: 6
   y[176] = y[84];
   y[177] = y[85];
   y[178] = y[86];
   y[184] = y[84];
   y[185] = y[85];
   y[186] = y[86];
   // dependent variables without operations
   y[0] = 0.;
   y[1] = 0.;
   y[2] = 0.1;
   y[3] = 0.0500000007450581;
   y[4] = 0.;
   y[5] = 0.;
   y[6] = 0.15;
   y[7] = 0.0500000007450581;
   y[8] = 0.;
   y[9] = 0.;
   y[10] = 0.2;
   y[11] = 0.0500000007450581;
   y[12] = 0.;
   y[13] = 0.;
   y[14] = 0.25;
   y[15] = 0.0500000007450581;
   y[16] = 0.;
   y[17] = 0.;
   y[18] = 0.3;
   y[19] = 0.0500000007450581;
   y[20] = 0.;
   y[21] = 0.;
   y[22] = 0.35;
   y[23] = 0.0500000007450581;
   y[24] = 0.;
   y[25] = 0.;
   y[26] = 0.4;
   y[27] = 0.0500000007450581;
   y[28] = 0.;
   y[29] = 0.;
   y[30] = 0.45;
   y[31] = 0.0500000007450581;
   y[32] = 0.;
   y[33] = 0.;
   y[34] = 0.5;
   y[35] = 0.0500000007450581;
   y[36] = 0.;
   y[37] = 0.;
   y[38] = 0.55;
   y[39] = 0.0500000007450581;
   y[40] = 0.;
   y[41] = 0.;
   y[42] = 0.6;
   y[43] = 0.0500000007450581;
   y[44] = 0.;
   y[45] = 0.;
   y[46] = 0.68;
   y[47] = 0.100000001490116;
   y[48] = 0.;
   y[49] = 0.1535;
   y[50] = 0.698;
   y[51] = 0.0500000007450581;
   y[55] = 0.0399999991059303;
   y[59] = 0.0350000001490116;
   y[63] = 0.0350000001490116;
   y[67] = 0.0350000001490116;
   y[71] = 0.0350000001490116;
   y[75] = 0.0350000001490116;
   y[79] = 0.0399999991059303;
   y[83] = 0.0399999991059303;
   y[87] = 0.0399999991059303;
   y[91] = 0.0399999991059303;
   y[95] = 0.0399999991059303;
   y[99] = 0.00999999977648258;
   y[103] = 0.00999999977648258;
   y[107] = 0.00999999977648258;
   y[111] = 0.00999999977648258;
   y[115] = 0.00999999977648258;
   y[119] = 0.00999999977648258;
   y[123] = 0.00999999977648258;
   y[127] = 0.00999999977648258;
   y[131] = 0.00999999977648258;
   y[135] = 0.00999999977648258;
   y[139] = 0.00999999977648258;
   y[143] = 0.00999999977648258;
   y[147] = 0.00999999977648258;
   y[151] = 0.00999999977648258;
   y[155] = 0.00999999977648258;
   y[156] = 0.;
   y[157] = 0.;
   y[158] = 0.41499999165535;
   y[159] = 0.365000009536743;
   y[160] = 0.;
   y[161] = 0.1535;
   y[162] = 0.698;
   y[163] = 0.0500000007450581;
   y[167] = 0.109999999403954;
   y[171] = 0.0599999986588955;
   y[175] = 0.0649999976158142;
   y[179] = 0.0399999991059303;
   y[183] = 0.0899999961256981;

        





//
// environment vs. robot collisions
//

// openarm_left_ee_base_link
if (sphere_environment_in_collision(environment,
                                    y[180],
                                    y[181],
                                    y[182],
                                    y[183]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[88],
                                        y[89],
                                        y[90],
                                        y[91]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[92],
                                        y[93],
                                        y[94],
                                        y[95]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[96],
                                        y[97],
                                        y[98],
                                        y[99]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[100],
                                        y[101],
                                        y[102],
                                        y[103]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[104],
                                        y[105],
                                        y[106],
                                        y[107]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[108],
                                        y[109],
                                        y[110],
                                        y[111]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[112],
                                        y[113],
                                        y[114],
                                        y[115]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[116],
                                        y[117],
                                        y[118],
                                        y[119]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[120],
                                        y[121],
                                        y[122],
                                        y[123]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[124],
                                        y[125],
                                        y[126],
                                        y[127]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[128],
                                        y[129],
                                        y[130],
                                        y[131]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[132],
                                        y[133],
                                        y[134],
                                        y[135]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[136],
                                        y[137],
                                        y[138],
                                        y[139]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[140],
                                        y[141],
                                        y[142],
                                        y[143]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[144],
                                        y[145],
                                        y[146],
                                        y[147]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[148],
                                        y[149],
                                        y[150],
                                        y[151]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[152],
                                        y[153],
                                        y[154],
                                        y[155]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link6
if (sphere_environment_in_collision(environment,
                                    y[176],
                                    y[177],
                                    y[178],
                                    y[179]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[84],
                                        y[85],
                                        y[86],
                                        y[87]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link5
if (sphere_environment_in_collision(environment,
                                    y[172],
                                    y[173],
                                    y[174],
                                    y[175]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[76],
                                        y[77],
                                        y[78],
                                        y[79]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[80],
                                        y[81],
                                        y[82],
                                        y[83]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link4
if (sphere_environment_in_collision(environment,
                                    y[168],
                                    y[169],
                                    y[170],
                                    y[171]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[68],
                                        y[69],
                                        y[70],
                                        y[71]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[72],
                                        y[73],
                                        y[74],
                                        y[75]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link3
if (sphere_environment_in_collision(environment,
                                    y[164],
                                    y[165],
                                    y[166],
                                    y[167]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[52],
                                        y[53],
                                        y[54],
                                        y[55]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[56],
                                        y[57],
                                        y[58],
                                        y[59]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[60],
                                        y[61],
                                        y[62],
                                        y[63]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[64],
                                        y[65],
                                        y[66],
                                        y[67]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_left_link2
if (sphere_environment_in_collision(environment,
                                    y[160],
                                    y[161],
                                    y[162],
                                    y[163]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[48],
                                        y[49],
                                        y[50],
                                        y[51]))
    {
        return false;
    }
    
}







//
// environment vs. robot collisions
//

// openarm_body_link0
if (sphere_environment_in_collision(environment,
                                    y[156],
                                    y[157],
                                    y[158],
                                    y[159]))
{
    
    
    if (sphere_environment_in_collision(environment,
                                        y[0],
                                        y[1],
                                        y[2],
                                        y[3]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[4],
                                        y[5],
                                        y[6],
                                        y[7]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[8],
                                        y[9],
                                        y[10],
                                        y[11]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[12],
                                        y[13],
                                        y[14],
                                        y[15]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[16],
                                        y[17],
                                        y[18],
                                        y[19]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[20],
                                        y[21],
                                        y[22],
                                        y[23]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[24],
                                        y[25],
                                        y[26],
                                        y[27]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[28],
                                        y[29],
                                        y[30],
                                        y[31]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[32],
                                        y[33],
                                        y[34],
                                        y[35]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[36],
                                        y[37],
                                        y[38],
                                        y[39]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[40],
                                        y[41],
                                        y[42],
                                        y[43]))
    {
        return false;
    }
    
    
    if (sphere_environment_in_collision(environment,
                                        y[44],
                                        y[45],
                                        y[46],
                                        y[47]))
    {
        return false;
    }
    
}



//
// robot self-collisions
//












// openarm_body_link0 vs. openarm_left_link4
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[168],
                                                 y[169],
                                                 y[170],
                                                 y[171]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[68 ],
                                                     y[69 ],
                                                     y[70 ],
                                                     y[71 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[72 ],
                                                     y[73 ],
                                                     y[74 ],
                                                     y[75 ]))
    {
        return false;
    }

    
    
}











// openarm_body_link0 vs. openarm_left_link5
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[172],
                                                 y[173],
                                                 y[174],
                                                 y[175]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
}











// openarm_body_link0 vs. openarm_left_link6
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[176],
                                                 y[177],
                                                 y[178],
                                                 y[179]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[84 ],
                                                     y[85 ],
                                                     y[86 ],
                                                     y[87 ]))
    {
        return false;
    }

    
    
}











// openarm_body_link0 vs. openarm_left_ee_base_link
if (sphere_sphere_self_collision<decltype(x[0])>(y[156],
                                                 y[157],
                                                 y[158],
                                                 y[159],
                                                 y[180],
                                                 y[181],
                                                 y[182],
                                                 y[183]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[0 ],
                                                     y[1 ],
                                                     y[2 ],
                                                     y[3 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[4 ],
                                                     y[5 ],
                                                     y[6 ],
                                                     y[7 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[8 ],
                                                     y[9 ],
                                                     y[10 ],
                                                     y[11 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[12 ],
                                                     y[13 ],
                                                     y[14 ],
                                                     y[15 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[16 ],
                                                     y[17 ],
                                                     y[18 ],
                                                     y[19 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[20 ],
                                                     y[21 ],
                                                     y[22 ],
                                                     y[23 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[24 ],
                                                     y[25 ],
                                                     y[26 ],
                                                     y[27 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[28 ],
                                                     y[29 ],
                                                     y[30 ],
                                                     y[31 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[32 ],
                                                     y[33 ],
                                                     y[34 ],
                                                     y[35 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[36 ],
                                                     y[37 ],
                                                     y[38 ],
                                                     y[39 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[40 ],
                                                     y[41 ],
                                                     y[42 ],
                                                     y[43 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[44 ],
                                                     y[45 ],
                                                     y[46 ],
                                                     y[47 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
}











// openarm_left_link2 vs. openarm_left_ee_base_link
if (sphere_sphere_self_collision<decltype(x[0])>(y[160],
                                                 y[161],
                                                 y[162],
                                                 y[163],
                                                 y[180],
                                                 y[181],
                                                 y[182],
                                                 y[183]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[88 ],
                                                     y[89 ],
                                                     y[90 ],
                                                     y[91 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[92 ],
                                                     y[93 ],
                                                     y[94 ],
                                                     y[95 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[96 ],
                                                     y[97 ],
                                                     y[98 ],
                                                     y[99 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[100 ],
                                                     y[101 ],
                                                     y[102 ],
                                                     y[103 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[104 ],
                                                     y[105 ],
                                                     y[106 ],
                                                     y[107 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[108 ],
                                                     y[109 ],
                                                     y[110 ],
                                                     y[111 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[112 ],
                                                     y[113 ],
                                                     y[114 ],
                                                     y[115 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[116 ],
                                                     y[117 ],
                                                     y[118 ],
                                                     y[119 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[120 ],
                                                     y[121 ],
                                                     y[122 ],
                                                     y[123 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[124 ],
                                                     y[125 ],
                                                     y[126 ],
                                                     y[127 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[128 ],
                                                     y[129 ],
                                                     y[130 ],
                                                     y[131 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[132 ],
                                                     y[133 ],
                                                     y[134 ],
                                                     y[135 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[136 ],
                                                     y[137 ],
                                                     y[138 ],
                                                     y[139 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[140 ],
                                                     y[141 ],
                                                     y[142 ],
                                                     y[143 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[144 ],
                                                     y[145 ],
                                                     y[146 ],
                                                     y[147 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[148 ],
                                                     y[149 ],
                                                     y[150 ],
                                                     y[151 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[48 ],
                                                     y[49 ],
                                                     y[50 ],
                                                     y[51 ],
                                                     y[152 ],
                                                     y[153 ],
                                                     y[154 ],
                                                     y[155 ]))
    {
        return false;
    }

    
    
}











// openarm_left_link3 vs. openarm_left_link5
if (sphere_sphere_self_collision<decltype(x[0])>(y[164],
                                                 y[165],
                                                 y[166],
                                                 y[167],
                                                 y[172],
                                                 y[173],
                                                 y[174],
                                                 y[175]))
{
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[52 ],
                                                     y[53 ],
                                                     y[54 ],
                                                     y[55 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[52 ],
                                                     y[53 ],
                                                     y[54 ],
                                                     y[55 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[56 ],
                                                     y[57 ],
                                                     y[58 ],
                                                     y[59 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[56 ],
                                                     y[57 ],
                                                     y[58 ],
                                                     y[59 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[60 ],
                                                     y[61 ],
                                                     y[62 ],
                                                     y[63 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[60 ],
                                                     y[61 ],
                                                     y[62 ],
                                                     y[63 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[64 ],
                                                     y[65 ],
                                                     y[66 ],
                                                     y[67 ],
                                                     y[76 ],
                                                     y[77 ],
                                                     y[78 ],
                                                     y[79 ]))
    {
        return false;
    }

    

    
    

    if (sphere_sphere_self_collision<decltype(x[0])>(y[64 ],
                                                     y[65 ],
                                                     y[66 ],
                                                     y[67 ],
                                                     y[80 ],
                                                     y[81 ],
                                                     y[82 ],
                                                     y[83 ]))
    {
        return false;
    }

    
    
}




        // attaching at openarm_left_ee_base_link
        set_attachment_pose(environment, to_isometry(&y[184]));

        //
        // attachment vs. environment collisions
        //
        if (attachment_environment_collision(environment))
        {
            return false;
        }

        //
        // attachment vs. robot collisions
        //

        
        
        
        

        // Attachment vs. openarm_body_link0
        if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                        y[156],
                                                        y[157],
                                                        y[158],
                                                        y[159]))
        {
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[0],
                                                            y[1],
                                                            y[2],
                                                            y[3]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[4],
                                                            y[5],
                                                            y[6],
                                                            y[7]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[8],
                                                            y[9],
                                                            y[10],
                                                            y[11]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[12],
                                                            y[13],
                                                            y[14],
                                                            y[15]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[16],
                                                            y[17],
                                                            y[18],
                                                            y[19]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[20],
                                                            y[21],
                                                            y[22],
                                                            y[23]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[24],
                                                            y[25],
                                                            y[26],
                                                            y[27]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[28],
                                                            y[29],
                                                            y[30],
                                                            y[31]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[32],
                                                            y[33],
                                                            y[34],
                                                            y[35]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[36],
                                                            y[37],
                                                            y[38],
                                                            y[39]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[40],
                                                            y[41],
                                                            y[42],
                                                            y[43]))
            {
                return false;
            }
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[44],
                                                            y[45],
                                                            y[46],
                                                            y[47]))
            {
                return false;
            }
            
        }
        
        
        
        

        // Attachment vs. openarm_left_link2
        if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                        y[160],
                                                        y[161],
                                                        y[162],
                                                        y[163]))
        {
            
            
            if (attachment_sphere_collision<decltype(x[0])>(environment,
                                                            y[48],
                                                            y[49],
                                                            y[50],
                                                            y[51]))
            {
                return false;
            }
            
        }
        

        return true;
    }

    static inline auto eefk(const std::array<float, 7> &x) noexcept -> Eigen::Isometry3f
    {
        std::array<float, 27> v;
        std::array<float, 12> y;

           v[0] = sin(x[0]);
   v[1] = cos(x[1]);
   v[2] = v[0] * v[1];
   v[3] = cos(x[2]);
   v[4] = -1. * -1. * (1. - v[3]) + v[3];
   v[5] = v[2] * v[4];
   v[6] = cos(x[0]);
   v[7] = -1. * -1. * (1. - v[1]) + v[1];
   v[8] = v[6] * v[7];
   v[9] = -1. * sin(x[1]);
   v[10] = v[0] * v[9];
   v[11] = -1. * sin(x[2]);
   v[12] = v[8] * v[3] + v[10] * v[11];
   v[13] = -1. * sin(x[3]);
   v[14] = cos(x[3]);
   v[15] = v[12] * v[13] + v[5] * v[14];
   v[16] = cos(x[4]);
   v[17] = -1. * -1. * (1. - v[16]) + v[16];
   v[18] = v[15] * v[17];
   y[0] = -0.0662500000000008 * v[2] + -0.15375 * v[5] + -0.0955000000000005 * v[15] + -0.120499999999998 * v[18];
   v[15] = 0. - v[9];
   v[2] = v[15] * v[4];
   v[19] = v[1] * v[11];
   v[20] = v[19] * v[13] + v[2] * v[14];
   v[21] = v[20] * v[17];
   y[1] = 0.1535 + -0.0662500000000008 * v[15] + -0.15375 * v[2] + -0.0955000000000005 * v[20] + -0.120499999999998 * v[21];
   v[20] = v[6] * v[1];
   v[4] = v[20] * v[4];
   v[7] = (- v[0]) * v[7];
   v[9] = v[6] * v[9];
   v[6] = v[7] * v[3] + v[9] * v[11];
   v[0] = v[6] * v[13] + v[4] * v[14];
   v[17] = v[0] * v[17];
   y[2] = 0.698 + -0.0662500000000008 * v[20] + -0.15375 * v[4] + -0.0955000000000005 * v[0] + -0.120499999999998 * v[17];
   v[13] = 0. - v[13];
   v[12] = v[12] * v[14] + v[5] * v[13];
   v[11] = 0. - v[11];
   v[5] = -1. * -1. * (1. - v[14]) + v[14];
   v[10] = (v[8] * v[11] + v[10] * v[3]) * v[5];
   v[8] = -1. * sin(x[4]);
   v[0] = v[12] * v[16] + v[10] * v[8];
   v[20] = cos(x[6]);
   v[15] = 0. - v[8];
   v[10] = v[12] * v[15] + v[10] * v[16];
   v[12] = sin(x[5]);
   v[22] = - v[12];
   v[23] = cos(x[5]);
   v[24] = v[10] * v[22] + v[18] * v[23];
   v[25] = sin(x[6]);
   v[26] = - v[25];
   y[3] = v[0] * v[20] + v[24] * v[26];
   v[19] = v[19] * v[14] + v[2] * v[13];
   v[1] = v[1] * v[3] * v[5];
   v[2] = v[19] * v[16] + v[1] * v[8];
   v[1] = v[19] * v[15] + v[1] * v[16];
   v[19] = v[1] * v[22] + v[21] * v[23];
   y[4] = v[2] * v[20] + v[19] * v[26];
   v[13] = v[6] * v[14] + v[4] * v[13];
   v[5] = (v[7] * v[11] + v[9] * v[3]) * v[5];
   v[8] = v[13] * v[16] + v[5] * v[8];
   v[5] = v[13] * v[15] + v[5] * v[16];
   v[22] = v[5] * v[22] + v[17] * v[23];
   y[5] = v[8] * v[20] + v[22] * v[26];
   y[6] = v[10] * v[23] + v[18] * v[12];
   y[7] = v[1] * v[23] + v[21] * v[12];
   y[8] = v[5] * v[23] + v[17] * v[12];
   y[9] = v[0] * v[25] + v[24] * v[20];
   y[10] = v[2] * v[25] + v[19] * v[20];
   y[11] = v[8] * v[25] + v[22] * v[20];


        return to_isometry(y.data());
    }
};
}

// NOLINTEND(*-magic-numbers)
