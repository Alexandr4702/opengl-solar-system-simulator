#version 450 core

struct texture_Pr {
    vec3 ambient;
    vec3 diffuse;
   vec3 specular;
   float shininess;
};

in struct data_to_pass
{
    vec2 v_texcoord;
    vec3 normal;
    vec4 positionWorld;
    vec4 posProjected;
    vec4 lightSystemCoordinateFragPos;
    vec4 localLightSpacePos;

    vec4 positionCam;
} to_fs;

uniform sampler2D colorTexture;

out vec4 fragColor;
uniform vec3 camPosition;

uniform float near_plane;
uniform float far_plane;
uniform float shadowFarPlane;

uniform vec3  ambient_coeffs;
uniform vec3  diffuse_coeffs;
uniform vec3 specular_coeffs;
uniform float shininess;
uniform vec3 lightPosition;

uniform sampler2D shadowMap;
uniform samplerCube PointShadowMap;
uniform sampler2D LocalShadowMap;
uniform bool localShadowEnabled;
uniform bool isLightSource;

vec3 gridSamplingDisk[20] = vec3[]
(
   vec3(1, 1,  1), vec3( 1, -1,  1), vec3(-1, -1,  1), vec3(-1, 1,  1),
   vec3(1, 1, -1), vec3( 1, -1, -1), vec3(-1, -1, -1), vec3(-1, 1, -1),
   vec3(1, 1,  0), vec3( 1, -1,  0), vec3(-1, -1,  0), vec3(-1, 1,  0),
   vec3(1, 0,  1), vec3(-1,  0,  1), vec3( 1,  0, -1), vec3(-1, 0, -1),
   vec3(0, 1,  1), vec3( 0, -1,  1), vec3( 0, -1, -1), vec3( 0, 1, -1)
);

float CalcShadowFactor(sampler2D shadowMap, vec4 LightSpacePos)
{
    vec3 ProjCoords = LightSpacePos.xyz / LightSpacePos.w;
    vec2 UVCoords;
    UVCoords.x = 0.5 * ProjCoords.x + 0.5;
    UVCoords.y = 0.5 * ProjCoords.y + 0.5;
    float z = 0.5 * ProjCoords.z + 0.5;
    float Depth = texture(shadowMap, UVCoords).x;
    // Depth = texture(shadowMap, vec2(0.5, 0.5)).x;
    // return Depth * 1000 - 999.2;
    return (Depth < z - 0.00001) ? 0: 1;
}

float PointsShadowCalculation(samplerCube shadowMap, vec3 fragPos)
{
    vec3 fragToLight = fragPos - lightPosition;
    float currentDepth = length(fragToLight);

    vec3 normal = normalize(to_fs.normal);
    vec3 lightDirection = normalize(-fragToLight);
    float bias = max(0.02 * (1.0 - dot(normal, lightDirection)), 0.002);
    float diskRadius = max(currentDepth * 0.002, 0.005);
    float visibility = 0.0;
    for (int sampleIndex = 0; sampleIndex < 20; ++sampleIndex)
    {
        float sampledDepth = texture(shadowMap,
                                     fragToLight + gridSamplingDisk[sampleIndex] * diskRadius).r;
        sampledDepth *= shadowFarPlane;
        visibility += currentDepth - bias <= sampledDepth ? 1.0 : 0.0;
    }
    float shadow = visibility / 20.0;

    // float shadow = 0.0;
    // float bias = 0.15;
    // int samples = 20;
    // float viewDistance = length(to_fs.positionCam.xyz - fragPos);
    // float diskRadius = (1.0 + (viewDistance / far_plane)) / 25.0;
    // for(int i = 0; i < samples; ++i)
    // {
    //     float closestDepth = texture(shadowMap, fragToLight + gridSamplingDisk[i] * diskRadius).r;
    //     closestDepth *= far_plane;   // undo mapping [0;1]
    //     if(currentDepth - bias > closestDepth)
    //         shadow += 1.0;
    // }
    // shadow /= float(samples);

    return shadow;
}

float LocalShadowCalculation(sampler2D shadowMap, vec4 lightSpacePos, vec3 fragPos)
{
    if (!localShadowEnabled)
        return 1.0;

    if (lightSpacePos.w <= 0.0)
        return 1.0;

    vec3 projected = lightSpacePos.xyz / lightSpacePos.w;
    projected = projected * 0.5 + 0.5;

    if (projected.x <= 0.0 || projected.x >= 1.0 ||
        projected.y <= 0.0 || projected.y >= 1.0 ||
        projected.z <= 0.0 || projected.z >= 1.0)
        return 1.0;

    vec3 normal = normalize(to_fs.normal);
    vec3 lightDirection = normalize(lightPosition - fragPos);
    float bias = max(0.0015 * (1.0 - dot(normal, lightDirection)), 0.00025);
    vec2 texelSize = 1.0 / vec2(textureSize(shadowMap, 0));

    float visibility = 0.0;
    for (int x = -1; x <= 1; ++x)
    {
        for (int y = -1; y <= 1; ++y)
        {
            float sampledDepth = texture(shadowMap,
                                         projected.xy + vec2(x, y) * texelSize).r;
            visibility += projected.z - bias <= sampledDepth ? 1.0 : 0.0;
        }
    }
    return visibility / 9.0;
}

vec4 PhongLight(vec3 Normal, vec3 lightDir, vec3 FragPos, vec3 lightColor, vec3 viewPos, texture_Pr material)
{
    // ambient
    vec3 ambient = lightColor;

    // diffuse
    vec3 norm = normalize(Normal);
    float diff = max(dot(norm, lightDir), 0.0);
    vec3 diffuse = lightColor * diff;

    // specular
    vec3 viewDir = normalize(viewPos - FragPos);
    vec3 reflectDir = reflect(-lightDir, norm);
    float spec = pow(max(dot(viewDir, reflectDir), 0.0), material.shininess);
    vec3 specular = lightColor * spec;

    vec3 result = ambient * material.ambient + diffuse * material.diffuse + specular * material.specular;
    vec4 FragColor = vec4(result, 1.0);
    return FragColor;
}

vec4 BllinPhongLight(vec3 Normal, vec3 lightDir, vec3 FragPos, vec3 lightColor, vec3 viewPos, texture_Pr material)
{
    // ambient
    vec3 ambient = lightColor;

    // diffuse
    vec3 norm = normalize(Normal);
    float diff = max(dot(norm, lightDir), 0.0);
    vec3 diffuse = lightColor * diff;

    // specular
    vec3 viewDir    = normalize(viewPos - FragPos);
    vec3 halfwayDir = normalize(lightDir + viewDir);
    float spec = pow(max(dot(norm, halfwayDir), 0.0), material.shininess);
    vec3 specular = lightColor * spec;

    vec3 result = ambient * material.ambient + diffuse * material.diffuse + specular * material.specular;
    vec4 FragColor = vec4(result, 1.0);
    return FragColor;
}

vec4 calcLight(vec3 Normal, vec3 lightPos, vec3 FragPos, vec3 lightColor, vec3 viewPos, texture_Pr material)
{
    vec3 lightDir = normalize(lightPos - FragPos);
    return PhongLight(Normal, lightDir, FragPos, lightColor, viewPos, material);
}

void main()
{
    vec3 lightColor = {1, 1, 1};
    vec4 temp = texture(colorTexture, to_fs.v_texcoord);
    if (temp.a < 0.05)
        discard;

    if (isLightSource)
    {
        fragColor = temp;
        return;
    }

    float globalShadow = PointsShadowCalculation(PointShadowMap, to_fs.positionWorld.xyz);
    float localShadow = LocalShadowCalculation(LocalShadowMap, to_fs.localLightSpacePos,
                                               to_fs.positionWorld.xyz);
    float shadowFactor = min(globalShadow, localShadow);
    texture_Pr texture_properties;
    texture_properties.ambient = temp.xyz * 0.04;
    texture_properties.diffuse = temp.xyz * diffuse_coeffs * shadowFactor;
    texture_properties.specular = temp.xyz * specular_coeffs * shadowFactor;
    texture_properties.shininess = shininess;

    fragColor = calcLight(to_fs.normal, lightPosition, to_fs.positionWorld.xyz, lightColor, camPosition, texture_properties);
    fragColor.a = temp.a;
    // fragColor = vec4(to_fs.posProjected.z, to_fs.posProjected.z, to_fs.posProjected.z, 1);
    // fragColor = texture(shadowMap, to_fs.v_texcoord);
    // fragColor = to_fs.lightPos;
    // fragColor = vec4(vec3(CalcShadowFactor(shadowMap, to_fs.lightSystemCoordinateFragPos)), 1);
    // fragColor = vec4(vec3(PointsShadowCalculation(PointShadowMap, to_fs.positionWorld.xyz)), 1);
}

