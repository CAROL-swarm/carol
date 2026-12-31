import org.gradle.kotlin.dsl.withType
import org.jetbrains.kotlin.gradle.tasks.KotlinCompilationTask

plugins {
    `java-library`
    alias(libs.plugins.gitSemVer)
    alias(libs.plugins.collektive)
    alias(libs.plugins.dokka)
    alias(libs.plugins.kotlin.jvm)
    alias(libs.plugins.kotlin.qa)
    alias(libs.plugins.multiJvmTesting)
    alias(libs.plugins.publishOnCentral)
}

group = "io.github.angelacorte"

dependencies {
    api(libs.collektive)
    api(libs.collektive.stdlib)
    api(libs.gurobi)
    implementation(libs.slf4j)
    testImplementation(libs.kotest.runner.junit5)
    testImplementation(libs.kotest.assertions.core)
}

tasks.withType<Test>().configureEach {
    useJUnitPlatform()
}

multiJvm {
    jvmVersionForCompilation.set(21)
}

publishOnCentral {
    repoOwner.set("angelacorte")
    projectLongName.set("CAROL")
    projectDescription.set(
        "Coordinated Aggregate Robotics with Online control Lyapunov and barrier functions: " +
            "distributed ADMM control with CLF/CBF constraints, built on Collektive and Gurobi",
    )
    projectUrl.set("https://github.com/angelacorte/carol-experiments")
    scmConnection.set("scm:git:https://github.com/angelacorte/carol-experiments")
}

// Signing disabled until SIGNING_KEY / SIGNING_PASSWORD are set up:
// signing {
//     val signingKey: String? by project
//     val signingPassword: String? by project
//     useInMemoryPgpKeys(signingKey, signingPassword)
// }

publishing {
    publications {
        withType<MavenPublication>().configureEach {
            artifactId = "carol"
            pom {
                developers {
                    developer {
                        name.set("Angela Cortecchia")
                        email.set("angela.cortecchia@unibo.it")
                        url.set("https://github.com/angelacorte")
                    }
                    developer {
                        name.set("Danilo Pianini")
                        email.set("danilo.pianini@unibo.it")
                    }
                    developer {
                        name.set("Alessandro Papadopoulos")
                        email.set("alpapa@dtu.dk")
                    }
                }
            }
        }
    }
}

tasks.withType<KotlinCompilationTask<*>>().all {
    compilerOptions {
        allWarningsAsErrors = false
    }
}
